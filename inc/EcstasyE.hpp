#pragma once
// Private native EcstasyE implementation contracts. No game state is owned here.
// Original paths inc/EcstasyE.hpp and inc/EcstasyDataE.hpp are recorded in BETA
// EcstasyE.obj; native Vulkan transport replaces the final PAL platform boundary.
#include "indep/inc/Ecstasy.hpp"
#include "indep/inc/NativeRenderSettings.hpp"
#include "indep/inc/eLight.hpp"
#include "indep/inc/eMath.hpp"
#include "indep/inc/Texture.hpp"
#include "bware/inc/bWare.hpp"
#include "bware/inc/bMath.hpp"
#include "bware/inc/bChunk.hpp"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <exception>
#include <iterator>
#include <limits>
#include <list>
#include <map>
#include <memory_resource>
#include <set>
#include <sstream>
#include <string>
#include <tuple>
#include <type_traits>
#include <unordered_map>
#include <vector>

namespace hp2 {
inline float ReadNativeRenderFloat(const std::uint8_t* bytes)
{
    const std::uint32_t bits=ReadU32(bytes);
    float value;
    std::memcpy(&value,&bits,sizeof(value));
    Require(std::isfinite(value),"Editor model has a non-finite bound");
    return value;
}

struct NativeVertexLighting {
    std::array<float,4> ambient{};
    std::array<std::array<float,3>,4> diffuse{},specular{};
    bool materialAlpha{},litSpecular{},alphaSpecular{},needReflection{};
};
inline NativeVertexLighting PrepareNativeVertexLighting(const SceneLightContext& context,
    const EditorMarkerLightMaterial& material,std::uint32_t flags)
{
    const auto* coefficients=material.NativeCoefficients();
    const bool materialAlpha=(flags&4u)!=0;
    const bool rgbSpecular=coefficients[8]!=0.0f || coefficients[9]!=0.0f ||
        coefficients[10]!=0.0f;
    const bool litSpecular=!material.nativePcPaint && (flags&0x80u) && (rgbSpecular ||
        (materialAlpha && coefficients[15]!=0.0f));
    const bool alphaSpecular=(flags&0x40u) && coefficients[15]!=0.0f;
    const bool needReflection=litSpecular || alphaSpecular;
    // PC Paint/Rubber shade the source atlas with the scene light itself.
    // The PS2 donor's colour-dependent FE/IG diffuse coefficients are not
    // PC shader operands. Keep the accepted frontend preview adaptation.
    const bool pcRaceDiffuse=material.nativePcPaint && material.nativePcPaint<3 &&
        material.nativeDomain==EditorMarkerLightMaterialDomain::InGame;
    NativeVertexLighting result;
    result.materialAlpha=materialAlpha;result.litSpecular=litSpecular;
    result.alphaSpecular=alphaSpecular;result.needReflection=needReflection;
    if(flags&0x80u)for(std::size_t axis=0;axis<4;++axis) {
        result.ambient[axis]=axis==3 && materialAlpha ? coefficients[14]:context.colorMatrix[12+axis];
        for(std::size_t light=0;light<3;++light) {
            result.diffuse[axis][light]=axis<3 ? context.colorMatrix[light*4+axis]*(pcRaceDiffuse ? 1.0f:coefficients[4+axis]):
                (materialAlpha ? 0.0f:context.colorMatrix[light*4+axis]);
            result.specular[axis][light]=axis<3 ? context.colorMatrix[light*4+axis]*coefficients[8+axis]:
                (materialAlpha && light==0 ? coefficients[15]:0.0f);
        }
    }
    return result;
}
}

#ifdef HP2_ENABLE_VULKAN
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef VK_USE_PLATFORM_WIN32_KHR
#define VK_USE_PLATFORM_WIN32_KHR
#endif
#include <windows.h>
#endif
#include <vulkan/vulkan.h>

namespace hp2 {
namespace ecstasy_detail {
struct NativePcieLink {
    unsigned generation{},width{},maximumGeneration{},maximumWidth{};
    bool known{};
    bool Narrow() const noexcept {
        return known && maximumGeneration && maximumGeneration<=3 && width && width<=4;
    }
};
inline void vkRequired(VkResult result,const char* action)
{
    if (result!=VK_SUCCESS)
        throw std::runtime_error(std::string(action)+" failed (VkResult "+std::to_string(result)+")");
}

// One owner serializes the actual VkQueue calls. Main-thread capture/recording
// can run while a driver blocks inside Present; no authored game state crosses
// this boundary. At most two complete submit/present jobs may be outstanding.
class VkNativeQueueDispatch final {
public:
    struct Source {
        VkImage color{};
        std::uint32_t width{},height{},logicalWidth{},logicalHeight{};
        VkExtent2D extent{};
        std::uint64_t generation{};
    };
    struct Job {
        VkCommandBuffer commands{};
        VkFence fence{};
        std::uint64_t serial{};
        Source source;
    };
    struct Result {
        std::uint64_t completed{},accepted{},jobs{},submitNanoseconds{},presentNanoseconds{},recreateAt{};
        std::uint64_t acquireNanoseconds{},acquireWaitNanoseconds{},recycleWaitNanoseconds{},blits{},reuses{},retireBatches{};
        std::uint64_t scenePresents{},deferredPresents{};
        VkResult failure{VK_SUCCESS};
        const char* failedAction{};
        std::exception_ptr exception;
    };
    VkNativeQueueDispatch(VkDevice device,VkQueue queue,std::uint32_t family,bool pumpSent,bool presentFenceSync,bool onWindowThread)
        :device_(device),queue_(queue),family_(family),presentFenceSync_(presentFenceSync),onWindowThread_(onWindowThread),pumpSent_(pumpSent) {
        if(!onWindowThread_)worker_=std::thread([this]{Run();});
    }
    ~VkNativeQueueDispatch() {Stop();ResetPresentation();}
    double Enqueue(const Job& job) {
        if(onWindowThread_) {
            Require(std::this_thread::get_id()==ownerThread_,"Win32 Vulkan queue called outside its window owner");
            Require(!executing_ && !stopping_,"Win32 Vulkan queue cannot be re-entered or restarted after stop");
            CheckStatus();issued_=job.serial;executing_=true;
            try {Execute(job,false);executing_=false;CheckStatus();}
            catch(...) {executing_=false;result_.exception=std::current_exception();faulted_.store(true,std::memory_order_release);throw;}
            return 0.0; // No producer/consumer backpressure; API durations are recorded separately.
        }
        const auto started=std::chrono::steady_clock::now();
        if(!jobs_.CanPush()) {
            std::unique_lock<std::mutex> lock(mutex_);
            Wait(lock,[&]{return jobs_.CanPush() || Failed() || exited_.load(std::memory_order_acquire);});
            Check(result_);
        }
        CheckStatus();
        Require(!stopping_ && !exited_.load(std::memory_order_acquire),"Native GPU submission owner has stopped");
        Require(jobs_.TryPush(job),"Native GPU mailbox exceeded its in-flight bound");issued_=job.serial;
        return std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-started).count();
    }
    bool WasSubmitted(std::uint64_t serial) const noexcept {
        return submitted_.load(std::memory_order_acquire)>=serial;
    }
    void EnsureSubmitted(std::uint64_t serial) {
        if(WasSubmitted(serial)) {CheckStatus();return;}
        Require(!onWindowThread_,"Window-owner scene fence was not submitted before its wait");
        std::unique_lock<std::mutex> lock(mutex_);
        Wait(lock,[&]{return WasSubmitted(serial) || Failed() || exited_.load(std::memory_order_acquire);});
        Check(result_);
        Require(WasSubmitted(serial),"Native GPU submission ended before its queued fence was submitted");
    }
    void Drain() {
        if(onWindowThread_) {CheckStatus();return;}
        std::unique_lock<std::mutex> lock(mutex_);
        draining_=true;
        Wait(lock,[&]{return result_.completed>=issued_ || exited_.load(std::memory_order_acquire);});
        draining_=false;
        Check(result_);
    }
    Result Snapshot() const {
        if(onWindowThread_)return result_;
        // Failure publication can occur before a job reaches its completed
        // snapshot. Preserve the existing immediate exception/status path.
        if(faulted_.load(std::memory_order_acquire)) {
            std::lock_guard<std::mutex> lock(mutex_);return result_;
        }
        return publishedResult_.Read();
    }
    bool OnWindowThread() const noexcept {return onWindowThread_;}
    void CheckStatus() const {if(faulted_.load(std::memory_order_acquire))Check(Snapshot());}
    std::uint64_t RecreateAt() const noexcept {return recreateAt_.load(std::memory_order_acquire);}
    static void Check(const Result& result) {
        if(result.exception)std::rethrow_exception(result.exception);
        if(result.failure!=VK_SUCCESS)vkRequired(result.failure,result.failedAction);
    }
    void InvalidateImages() noexcept {invalidateImages_.store(true,std::memory_order_release);}
    void SetPresentationActive(bool active) noexcept {presentationActive_.store(active,std::memory_order_release);}
    // Main owner calls these only after Drain + device idle, or before any
    // job exists. All active image/acquire/transfer state belongs to Run().
    void ResetPresentation() noexcept {
        // Acquire completion is independent of queue/device idle. Retain its
        // fence and semaphore until the one borrowed image really is ready.
        if(acquiredImagePending_) {
            VkResult ready;
            do {
#ifdef _WIN32
                if(pumpSent_) {
                    MSG message{};(void)PeekMessageW(&message,nullptr,0,0,PM_NOREMOVE|PM_QS_SENDMESSAGE);
                }
#endif
                ready=vkWaitForFences(device_,1,&acquireFence_,VK_TRUE,100000u);
            }while(ready==VK_TIMEOUT);
        }
        acquiredImagePending_=false;lastPresentedGeneration_=0;
        for(auto& slot:presents_) {
            // Present fences retire the semaphore payloads as well as the
            // queue operation. DeviceWaitIdle alone is not that contract.
            if(slot.pending)(void)vkWaitForFences(device_,1,&slot.retired,VK_TRUE,UINT64_MAX);
            if(slot.retired)vkDestroyFence(device_,slot.retired,nullptr);
            if(slot.acquired)vkDestroySemaphore(device_,slot.acquired,nullptr);
            if(slot.finished)vkDestroySemaphore(device_,slot.finished,nullptr);
        }
        presents_.clear();nextPresent_=0;retirementSerial_=0;
        for(auto semaphore:finished_)vkDestroySemaphore(device_,semaphore,nullptr);
        finished_.clear();images_.clear();contents_.clear();
        for(auto& slot:copies_) {
            if(slot.fence)vkDestroyFence(device_,slot.fence,nullptr);
            slot={};
        }
        if(acquireFence_)vkDestroyFence(device_,acquireFence_,nullptr);
        if(presentPool_)vkDestroyCommandPool(device_,presentPool_,nullptr);
        acquireFence_=VK_NULL_HANDLE;presentPool_=VK_NULL_HANDLE;swapchain_=VK_NULL_HANDLE;nextCopy_=0;
    }
    void ConfigurePresentation(VkSwapchainKHR swapchain,const std::vector<VkImage>& images) {
        ResetPresentation();swapchain_=swapchain;images_=images;
        if(!swapchain_)return;
        contents_.resize(images.size());finished_.resize(images.size());
        VkCommandPoolCreateInfo pool{};pool.sType=VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO;
        pool.queueFamilyIndex=family_;pool.flags=VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
        vkRequired(vkCreateCommandPool(device_,&pool,nullptr,&presentPool_),"vkCreateCommandPool(WSI owner)");
        VkFenceCreateInfo fence{};fence.sType=VK_STRUCTURE_TYPE_FENCE_CREATE_INFO;fence.flags=VK_FENCE_CREATE_SIGNALED_BIT;
        vkRequired(vkCreateFence(device_,&fence,nullptr,&acquireFence_),"vkCreateFence(WSI acquire)");
        for(auto& slot:copies_) {
            vkRequired(vkCreateFence(device_,&fence,nullptr,&slot.fence),"vkCreateFence(WSI copy)");
            slot.transfers.resize(images.size());
        }
        VkSemaphoreCreateInfo semaphore{};semaphore.sType=VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO;
        if(presentFenceSync_) {
            // WSI may retire semaphore payloads later than the image itself
            // becomes acquirable. Do not turn that bookkeeping latency into
            // an image/frame queue limit. This bounded pool adds no images or
            // issued jobs; every reused slot still checks its real fence.
            presents_.resize((std::max<std::size_t>(256,images.size()+1)+63)/64*64);
            VkFenceCreateInfo retirement=fence;retirement.flags=0;
            for(auto& slot:presents_) {
                vkRequired(vkCreateFence(device_,&retirement,nullptr,&slot.retired),"vkCreateFence(WSI present retired)");
                vkRequired(vkCreateSemaphore(device_,&semaphore,nullptr,&slot.acquired),"vkCreateSemaphore(WSI acquired)");
                vkRequired(vkCreateSemaphore(device_,&semaphore,nullptr,&slot.finished),"vkCreateSemaphore(WSI finished)");
            }
        }else for(auto& value:finished_)vkRequired(vkCreateSemaphore(device_,&semaphore,nullptr,&value),"vkCreateSemaphore(WSI image)");
    }
    void Stop() noexcept {
        if(onWindowThread_) {stopping_=true;return;}
        if(!worker_.joinable())return;
        {
            std::lock_guard<std::mutex> lock(mutex_);stopping_=true;
        }
        jobs_.Stop();
        std::unique_lock<std::mutex> lock(mutex_);
        Wait(lock,[&]{return exited_.load(std::memory_order_acquire);});
        lock.unlock();worker_.join();
    }
private:
    struct Transfer {VkCommandBuffer commands{};Source source;bool recorded{};};
    struct CopySlot {VkFence fence{};bool pending{};std::vector<Transfer> transfers;};
    struct PresentSlot {VkSemaphore acquired{},finished{};VkFence retired{};std::uint64_t order{};bool pending{};};
    static bool SameSource(const Source& a,const Source& b,bool generation) noexcept {
        return a.color==b.color && a.width==b.width && a.height==b.height &&
            a.logicalWidth==b.logicalWidth && a.logicalHeight==b.logicalHeight &&
            a.extent.width==b.extent.width && a.extent.height==b.extent.height &&
            (!generation || (a.generation && a.generation==b.generation));
    }
    static std::uint64_t Nanoseconds(std::chrono::steady_clock::time_point started) {
        return static_cast<std::uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now()-started).count());
    }
    void ImageBarrier(VkCommandBuffer commands,VkImage image,VkImageLayout before,VkImageLayout after,
        VkAccessFlags src,VkAccessFlags dst,VkPipelineStageFlags from,VkPipelineStageFlags to) {
        VkImageMemoryBarrier barrier{};barrier.sType=VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
        barrier.oldLayout=before;barrier.newLayout=after;barrier.srcAccessMask=src;barrier.dstAccessMask=dst;
        barrier.srcQueueFamilyIndex=barrier.dstQueueFamilyIndex=VK_QUEUE_FAMILY_IGNORED;
        barrier.image=image;barrier.subresourceRange={VK_IMAGE_ASPECT_COLOR_BIT,0,1,0,1};
        vkCmdPipelineBarrier(commands,from,to,0,0,nullptr,0,nullptr,1,&barrier);
    }
    void RecordCopy(Transfer& transfer,const Source& source,std::uint32_t image) {
        if(!transfer.commands) {
            VkCommandBufferAllocateInfo allocate{};allocate.sType=VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
            allocate.commandPool=presentPool_;allocate.level=VK_COMMAND_BUFFER_LEVEL_PRIMARY;allocate.commandBufferCount=1;
            vkRequired(vkAllocateCommandBuffers(device_,&allocate,&transfer.commands),"vkAllocateCommandBuffers(WSI copy)");
        }
        if(transfer.recorded && SameSource(transfer.source,source,false))return;
        vkRequired(vkResetCommandBuffer(transfer.commands,0),"vkResetCommandBuffer(WSI copy)");
        VkCommandBufferBeginInfo begin{};begin.sType=VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
        vkRequired(vkBeginCommandBuffer(transfer.commands,&begin),"vkBeginCommandBuffer(WSI copy)");
        const auto command=transfer.commands;const auto target=images_[image];
        ImageBarrier(command,target,VK_IMAGE_LAYOUT_UNDEFINED,VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,0,VK_ACCESS_TRANSFER_WRITE_BIT,
            VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT,VK_PIPELINE_STAGE_TRANSFER_BIT);
        const double scale=std::min(static_cast<double>(source.extent.width)/source.logicalWidth,
            static_cast<double>(source.extent.height)/source.logicalHeight);
        const auto width=std::min(source.extent.width,static_cast<std::uint32_t>(std::lround(source.logicalWidth*scale)));
        const auto height=std::min(source.extent.height,static_cast<std::uint32_t>(std::lround(source.logicalHeight*scale)));
        const auto left=static_cast<std::int32_t>((source.extent.width-width)/2);
        const auto top=static_cast<std::int32_t>((source.extent.height-height)/2);
        if(width!=source.extent.width || height!=source.extent.height) {
            const VkClearColorValue black{{0,0,0,1}};const VkImageSubresourceRange range{VK_IMAGE_ASPECT_COLOR_BIT,0,1,0,1};
            vkCmdClearColorImage(command,target,VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,&black,1,&range);
            ImageBarrier(command,target,VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
                VK_ACCESS_TRANSFER_WRITE_BIT,VK_ACCESS_TRANSFER_WRITE_BIT,VK_PIPELINE_STAGE_TRANSFER_BIT,VK_PIPELINE_STAGE_TRANSFER_BIT);
        }
        VkImageBlit blit{};blit.srcSubresource={VK_IMAGE_ASPECT_COLOR_BIT,0,0,1};blit.dstSubresource=blit.srcSubresource;
        blit.srcOffsets[1]={static_cast<std::int32_t>(source.width),static_cast<std::int32_t>(source.height),1};
        blit.dstOffsets[0]={left,top,0};blit.dstOffsets[1]={left+static_cast<std::int32_t>(width),top+static_cast<std::int32_t>(height),1};
        vkCmdBlitImage(command,source.color,VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,target,VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,1,&blit,
            width==source.width && height==source.height?VK_FILTER_NEAREST:VK_FILTER_LINEAR);
        ImageBarrier(command,target,VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,VK_IMAGE_LAYOUT_PRESENT_SRC_KHR,VK_ACCESS_TRANSFER_WRITE_BIT,0,
            VK_PIPELINE_STAGE_TRANSFER_BIT,VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT);
        vkRequired(vkEndCommandBuffer(command),"vkEndCommandBuffer(WSI copy)");
        transfer.source=source;transfer.recorded=true;
    }
    VkResult Present(const Source& source,Result& measured) {
        if(!swapchain_)return VK_SUCCESS;
        if(!presentationActive_.load(std::memory_order_acquire))return VK_NOT_READY;
        PresentSlot* presentSlot=nullptr;
        if(presentFenceSync_) {
            if(nextPresent_%64==0) {
                std::array<VkFence,64> fences{};bool ordered=true;
                const auto base=presents_[nextPresent_].order;
                for(std::size_t index=0;index<fences.size();++index) {
                    const auto& slot=presents_[nextPresent_+index];fences[index]=slot.retired;
                    ordered=ordered && slot.pending && slot.order==base+index;
                }
                if(ordered) {
                    const auto ready=vkGetFenceStatus(device_,fences.back());
                    if(ready==VK_SUCCESS) {
                        // maintenance1 guarantees present fences on the same
                        // swapchain/queue signal in order. A signaled last
                        // fence therefore retires this entire source-ordered
                        // group; reset them in one driver call, not 64 calls.
                        vkRequired(vkResetFences(device_,static_cast<std::uint32_t>(fences.size()),fences.data()),"vkResetFences(WSI retired group)");
                        for(std::size_t index=0;index<fences.size();++index)presents_[nextPresent_+index].pending=false;
                        ++measured.retireBatches;
                    }else if(ready!=VK_NOT_READY)vkRequired(ready,"vkGetFenceStatus(WSI retired group)");
                }
            }
            presentSlot=&presents_[nextPresent_];
            if(presentSlot->pending) {
                const auto state=vkGetFenceStatus(device_,presentSlot->retired);
                if(state==VK_NOT_READY) {
                    // No image has been acquired yet. Keep the semaphore payload owned
                    // by this pending present and let the window owner process events.
                    const auto started=std::chrono::steady_clock::now();
                    const auto ready=vkWaitForFences(device_,1,&presentSlot->retired,VK_TRUE,100000u);
                    measured.recycleWaitNanoseconds+=Nanoseconds(started);
                    if(ready!=VK_TIMEOUT)vkRequired(ready,"vkWaitForFences(WSI present reuse)");
                    return VK_NOT_READY;
                }else vkRequired(state,"vkGetFenceStatus(WSI present reuse)");
                vkRequired(vkResetFences(device_,1,&presentSlot->retired),"vkResetFences(WSI present reuse)");
                presentSlot->pending=false;
            }
        }
        // Check transfer storage before acquiring an image: a skipped frame
        // then has no image/semaphore obligation to abandon or reuse.
        if(copies_[nextCopy_].pending) {
            const auto ready=vkGetFenceStatus(device_,copies_[nextCopy_].fence);
            if(ready==VK_NOT_READY) {
                const auto started=std::chrono::steady_clock::now();
                const auto waited=vkWaitForFences(device_,1,&copies_[nextCopy_].fence,VK_TRUE,100000u);
                measured.recycleWaitNanoseconds+=Nanoseconds(started);
                if(waited==VK_TIMEOUT)return VK_NOT_READY;
                vkRequired(waited,"vkWaitForFences(WSI transfer availability)");
            }else vkRequired(ready,"vkGetFenceStatus(WSI transfer availability)");
        }
        const auto acquireStarted=std::chrono::steady_clock::now();
        // An acquire semaphore is waited by the copy submission, or directly
        // by Present for an unchanged image. Its existing present-retirement
        // fence protects reuse of BOTH semaphore payloads. Wait for this
        // image on the host before issuing its copy; otherwise a delayed WSI
        // acquire can stall subsequent scene submissions on the same queue.
        if(!acquiredImagePending_) {
            vkRequired(vkResetFences(device_,1,&acquireFence_),"vkResetFences(WSI acquire)");
            VkResult acquired;
            do {
                acquired=vkAcquireNextImageKHR(device_,swapchain_,100000u,presentSlot?presentSlot->acquired:VK_NULL_HANDLE,
                    acquireFence_,&acquiredImage_);
                if(acquired==VK_TIMEOUT || acquired==VK_NOT_READY) {
                    std::lock_guard<std::mutex> lock(mutex_);
                    if(stopping_ || draining_) {measured.acquireNanoseconds+=Nanoseconds(acquireStarted);return VK_TIMEOUT;}
                    // No image was acquired, so there is nothing to release.
                    // Return control to the window owner instead of trapping a
                    // bounded queue forever while an occluded surface cannot progress.
                    if(Nanoseconds(acquireStarted)>=1000000u) {
                        measured.acquireNanoseconds+=Nanoseconds(acquireStarted);return VK_TIMEOUT;
                    }
                }
            }while(acquired==VK_TIMEOUT || acquired==VK_NOT_READY);
            if(acquired==VK_ERROR_OUT_OF_DATE_KHR) {measured.acquireNanoseconds+=Nanoseconds(acquireStarted);return acquired;}
            if(acquired!=VK_SUBOPTIMAL_KHR)vkRequired(acquired,"vkAcquireNextImageKHR(WSI owner)");
            acquiredImagePending_=true;acquiredSuboptimal_=acquired==VK_SUBOPTIMAL_KHR;
        }
        measured.acquireNanoseconds+=Nanoseconds(acquireStarted);
        const auto readyStarted=std::chrono::steady_clock::now();
        const auto ready=vkWaitForFences(device_,1,&acquireFence_,VK_TRUE,100000u);
        measured.acquireWaitNanoseconds+=Nanoseconds(readyStarted);
        // Keep exactly one acquired image (including semaphore and fence)
        // across this retry. A newer scene may submit and replace the source
        // before readiness; never reacquire or queue a GPU wait on old WSI.
        if(ready==VK_TIMEOUT)return VK_NOT_READY;
        vkRequired(ready,"vkWaitForFences(WSI current image ready)");
        const auto image=acquiredImage_;
        if(invalidateImages_.exchange(false,std::memory_order_acq_rel))for(auto& content:contents_)content={};
        const bool copied=!SameSource(contents_[image],source,true);
        if(copied) {
            auto& slot=copies_[nextCopy_];
            if(slot.pending)vkRequired(vkWaitForFences(device_,1,&slot.fence,VK_TRUE,UINT64_MAX),"vkWaitForFences(WSI copy)");
            auto& transfer=slot.transfers[image];RecordCopy(transfer,source,image);
            VkSubmitInfo submit{};submit.sType=VK_STRUCTURE_TYPE_SUBMIT_INFO;
            const VkPipelineStageFlags stage=VK_PIPELINE_STAGE_TRANSFER_BIT;
            if(presentSlot) {submit.waitSemaphoreCount=1;submit.pWaitSemaphores=&presentSlot->acquired;submit.pWaitDstStageMask=&stage;}
            submit.commandBufferCount=1;submit.pCommandBuffers=&transfer.commands;
            submit.signalSemaphoreCount=1;submit.pSignalSemaphores=presentSlot?&presentSlot->finished:&finished_[image];
            vkRequired(vkResetFences(device_,1,&slot.fence),"vkResetFences(WSI copy)");
            const auto started=std::chrono::steady_clock::now();
            vkRequired(vkQueueSubmit(queue_,1,&submit,slot.fence),"vkQueueSubmit(WSI copy)");
            measured.submitNanoseconds+=Nanoseconds(started);++measured.blits;
            slot.pending=true;nextCopy_=(nextCopy_+1)%copies_.size();contents_[image]=source;
        }else ++measured.reuses;
        VkPresentInfoKHR present{};present.sType=VK_STRUCTURE_TYPE_PRESENT_INFO_KHR;
        VkSwapchainPresentFenceInfoEXT retirement{};retirement.sType=VK_STRUCTURE_TYPE_SWAPCHAIN_PRESENT_FENCE_INFO_EXT;
        if(presentSlot) {
            retirement.swapchainCount=1;retirement.pFences=&presentSlot->retired;present.pNext=&retirement;
            present.waitSemaphoreCount=1;present.pWaitSemaphores=copied?&presentSlot->finished:&presentSlot->acquired;
        }else {present.waitSemaphoreCount=copied?1u:0u;present.pWaitSemaphores=copied?&finished_[image]:nullptr;}
        present.swapchainCount=1;present.pSwapchains=&swapchain_;present.pImageIndices=&image;
        const auto started=std::chrono::steady_clock::now();
        const auto result=vkQueuePresentKHR(queue_,&present);measured.presentNanoseconds+=Nanoseconds(started);
        acquiredImagePending_=false;
        if(presentSlot) {
            presentSlot->pending=result==VK_SUCCESS || result==VK_SUBOPTIMAL_KHR ||
                result==VK_ERROR_OUT_OF_DATE_KHR || result==VK_ERROR_SURFACE_LOST_KHR;
            if(presentSlot->pending)presentSlot->order=++retirementSerial_;
            nextPresent_=(nextPresent_+1)%presents_.size();
        }
        if(result==VK_SUCCESS || result==VK_SUBOPTIMAL_KHR) {
            ++measured.accepted;
            if(source.generation && source.generation!=lastPresentedGeneration_) {
                ++measured.scenePresents;lastPresentedGeneration_=source.generation;
            }
        }
        return result==VK_SUCCESS && acquiredSuboptimal_?VK_SUBOPTIMAL_KHR:result;
    }
    bool Failed() const noexcept {return result_.failure!=VK_SUCCESS || result_.exception!=nullptr;}
    template<class Predicate>void Wait(std::unique_lock<std::mutex>& lock,Predicate ready) {
        while(!ready()) {
#ifdef _WIN32
            if(pumpSent_) {
                // Win32 WSI may synchronously message the HWND owner. Dispatch
                // sent messages while waiting, leaving posted input/WM_QUIT for
                // the host's chronological PollEvents path.
                lock.unlock();MSG message{};
                (void)PeekMessageW(&message,nullptr,0,0,PM_NOREMOVE|PM_QS_SENDMESSAGE);
                lock.lock();
            }
#endif
            progress_.wait_for(lock,std::chrono::microseconds(100),ready);
        }
    }
    void Execute(const Job& job,bool mailbox) {
        const bool failed=faulted_.load(std::memory_order_acquire);
        VkResult submitted=VK_SUCCESS,presented=VK_SUCCESS;Result measured;
        if(!failed && job.commands) {
            VkSubmitInfo submit{};submit.sType=VK_STRUCTURE_TYPE_SUBMIT_INFO;
            submit.commandBufferCount=1;submit.pCommandBuffers=&job.commands;
            const auto started=std::chrono::steady_clock::now();
            submitted=vkQueueSubmit(queue_,1,&submit,job.fence);
            measured.submitNanoseconds+=Nanoseconds(started);
        }
        if(job.commands) {
            std::lock_guard<std::mutex> lock(mutex_);
            if(submitted!=VK_SUCCESS && !Failed()) {
                result_.failure=submitted;result_.failedAction="vkQueueSubmit(async native queue)";
                faulted_.store(true,std::memory_order_release);
            }
            // Fence polling/reset on the producer is forbidden until
            // the driver's VkQueueSubmit call has returned.
            submitted_.store(job.serial,std::memory_order_release);
        }
        if(job.commands && mailbox)progress_.notify_all();
        if(!failed && submitted==VK_SUCCESS)presented=Present(job.source,measured);
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if(!failed && submitted==VK_SUCCESS && swapchain_) {
                if(presented==VK_SUBOPTIMAL_KHR || presented==VK_ERROR_OUT_OF_DATE_KHR) {
                    result_.recreateAt=job.serial;recreateAt_.store(job.serial,std::memory_order_release);
                }
                else if(presented!=VK_SUCCESS && presented!=VK_TIMEOUT && presented!=VK_NOT_READY && !Failed()) {
                    result_.failure=presented;result_.failedAction="vkQueuePresentKHR(async native queue)";
                    faulted_.store(true,std::memory_order_release);
                }
            }
            result_.accepted+=measured.accepted;result_.submitNanoseconds+=measured.submitNanoseconds;
            result_.presentNanoseconds+=measured.presentNanoseconds;result_.acquireNanoseconds+=measured.acquireNanoseconds;
            result_.acquireWaitNanoseconds+=measured.acquireWaitNanoseconds;result_.recycleWaitNanoseconds+=measured.recycleWaitNanoseconds;
            result_.blits+=measured.blits;result_.reuses+=measured.reuses;
            result_.retireBatches+=measured.retireBatches;
            result_.scenePresents+=measured.scenePresents;
            if(presented==VK_TIMEOUT || presented==VK_NOT_READY)++result_.deferredPresents;
            if(!job.commands)submitted_.store(job.serial,std::memory_order_release);
            ++result_.jobs;result_.completed=job.serial;if(mailbox)jobs_.Complete();
            publishedResult_.Publish(result_);
        }
        if(mailbox)progress_.notify_all();
    }
    void Run() noexcept {
        try {
            for(;;) {
                Job job;if(!jobs_.Wait(job))break;
                Execute(job,true);
            }
        } catch(...) {
            std::lock_guard<std::mutex> lock(mutex_);result_.exception=std::current_exception();faulted_.store(true,std::memory_order_release);
        }
        {std::lock_guard<std::mutex> lock(mutex_);exited_.store(true,std::memory_order_release);}
        progress_.notify_all();
    }
    VkDevice device_{};
    VkQueue queue_{};
    std::uint32_t family_{};
    VkSwapchainKHR swapchain_{};
    VkCommandPool presentPool_{};
    VkFence acquireFence_{};
    std::vector<VkImage> images_;
    std::vector<VkSemaphore> finished_;
    std::vector<Source> contents_;
    std::array<CopySlot,2> copies_;
    std::size_t nextCopy_{};
    std::vector<PresentSlot> presents_;
    std::size_t nextPresent_{};
    std::uint64_t retirementSerial_{};
    std::uint32_t acquiredImage_{};
    bool acquiredImagePending_{},acquiredSuboptimal_{};
    std::uint64_t lastPresentedGeneration_{};
    bool presentFenceSync_{};
    bool onWindowThread_{},executing_{};
    std::atomic<bool> invalidateImages_{false};
    std::atomic<bool> presentationActive_{true};
    bool pumpSent_{},stopping_{},draining_{};
    mutable std::mutex mutex_;
    std::condition_variable progress_;
    NativeFrameMailbox<Job> jobs_;
    std::uint64_t issued_{};
    Result result_;
    NativeLatestSnapshot<Result> publishedResult_;
    std::atomic<std::uint64_t> submitted_{0};
    std::atomic<std::uint64_t> recreateAt_{0};
    std::atomic<bool> faulted_{false};
    std::atomic<bool> exited_{false};
    const std::thread::id ownerThread_{std::this_thread::get_id()};
    std::thread worker_;
};

struct VkTrackUv {std::array<float,6> values{};};

struct VkVertex {
    std::array<float,4> position;std::array<float,3> uvq;std::array<float,4> color;
    // Constant per original strip, carried with vertices so adjacent strips
    // with different K can still share the same native draw/material state.
    std::array<float,2> lod{};
    std::uint32_t glyphBoundsIndex{};
    std::array<float,3> normal{};
};
using VkNativeDrawPush = NativeVulkanDrawPush;
struct VkTrackDrawPush {VkNativeDrawPush source;std::array<float,4> fog;};
static_assert(sizeof(VkTrackDrawPush)==128 && offsetof(VkTrackDrawPush,fog)==112,"Dedicated track fog push layout changed");

// One job packs a disjoint raw source range on a cold geometry-cache miss.
// Texture resolution, topology and draw order stay on the recording thread;
// no CPU job evaluates lighting or reflection for the native Vulkan path.
struct VkSolidStripJob {
    const EcstasyDrawCommand* draw{};
    std::uint32_t destination{};
    std::array<float,2> scroll{},lod{};
    std::uint32_t glyphBoundsIndex{};
    std::uint32_t workUnits{};
    std::array<std::uint8_t,48> sourceOrder{};
    std::uint8_t count{};
    bool reflection{},targetSample{};
    bool lineTopology{};
    VkVertex* residentOutput{};
};
// Windows/Vulkan decoding of the original packed SCUFFS coverage channel.
// Lit/reflection passes and source RGBA keep their independent alpha owners.
inline bool NativePackedDamageCoverage(const VkSolidStripJob& job) noexcept
{
    const auto& strip=*job.draw->strip;
    return (strip.flags&0x0800u) && strip.sourceColors.empty() &&
        !(job.draw->drawFlags&0xc0u) && !job.reflection;
}
inline std::uint32_t NativePendingVertexWork(const VkSolidStripJob& job)
{
    return job.count;
}

struct VkNativeStripWorkRange {
    std::size_t first{},last{};
};

struct VkSolidTopology {
    std::array<std::uint8_t,48> sourceOrder{};
    std::array<std::uint8_t,138> indices{};
    std::uint32_t indexCount{};
    std::uint8_t count{};
};

// Only topology inputs are captured here. Positions, UVs and lighting still
// have their normal owners and are evaluated independently for each view.
struct VkSolidTopologyInputs {
    std::size_t count{},uniqueCount{},triangleCount{},preparedCount{};
    std::uint64_t disableMask{},preparedMask{};
    std::array<std::uint8_t,48> unique{};
    std::array<std::uint8_t,138> triangles{};
    bool Matches(const EditorMarkerSolidGeometry::Strip& strip) const {
        return count==strip.positions.size() && uniqueCount==strip.nativeUniqueOrder.size() &&
            triangleCount==strip.nativeTriangleOrder.size() && preparedCount==strip.nativeTopologyCount &&
            disableMask==strip.drawDisableMask && preparedMask==strip.nativeTopologyMask &&
            (!uniqueCount || std::memcmp(unique.data(),strip.nativeUniqueOrder.data(),uniqueCount)==0) &&
            (!triangleCount || std::memcmp(triangles.data(),strip.nativeTriangleOrder.data(),triangleCount)==0);
    }
    void Capture(const EditorMarkerSolidGeometry::Strip& strip) {
        count=strip.positions.size();uniqueCount=strip.nativeUniqueOrder.size();
        triangleCount=strip.nativeTriangleOrder.size();preparedCount=strip.nativeTopologyCount;
        disableMask=strip.drawDisableMask;preparedMask=strip.nativeTopologyMask;
        if(uniqueCount)std::memcpy(unique.data(),strip.nativeUniqueOrder.data(),uniqueCount);
        if(triangleCount)std::memcpy(triangles.data(),strip.nativeTriangleOrder.data(),triangleCount);
    }
};

inline VkSolidTopology DecodeNativeSolidTopology(const EditorMarkerSolidGeometry::Strip& strip,bool lines=false,
    std::uint64_t viewDisableMask=0)
{
    const auto count=strip.positions.size();
    const auto disableMask=strip.drawDisableMask|viewDisableMask;
    Require(count<=48 && strip.nativeUniqueOrder.size()<=48 && strip.nativeTriangleOrder.size()<=138,
        "Native strip topology exceeds its source packet bound");
    VkSolidTopology result;std::array<std::uint8_t,48> decoded{};std::uint64_t mask{};
    const auto vertex=[&](std::size_t index) {
        Require(index<count && result.count<48,"Native strip vertex ordinal is invalid");
        decoded[index]=result.count;result.sourceOrder[result.count++]=static_cast<std::uint8_t>(index);
        mask|=std::uint64_t(1)<<index;
    };
    if(lines) {
        // PAL AttachMicroCode selects GS LINE_STRIP, not triangle outlines.
        // XYZ with ADC1 still advances the vertex FIFO but suppresses its
        // draw kick. Explicit pairs preserve that exact FIFO/ADC sequence.
        for(std::size_t current=1;current<count;++current) {
            if(disableMask&(std::uint64_t(1)<<current))continue;
            for(const auto index:{current-1,current}) {
                if(!(mask&(std::uint64_t(1)<<index)))vertex(index);
                result.indices[result.indexCount++]=decoded[index];
            }
        }
    } else if(strip.nativeTopologyCount==count && strip.nativeTopologyMask==disableMask) {
        for(const auto index:strip.nativeUniqueOrder)vertex(index);
        for(const auto index:strip.nativeTriangleOrder) {
            Require(index<count && (mask&(std::uint64_t(1)<<index)),
                "Native triangle references an absent source vertex");
            result.indices[result.indexCount++]=decoded[index];
        }
    } else {
        for(std::size_t triangle=2;triangle<count;++triangle) {
            if(disableMask&(std::uint64_t(1)<<triangle))continue;
            const std::size_t corners[]={triangle-2+(triangle&1u),triangle-1-(triangle&1u),triangle};
            for(const auto index:corners) {
                if(!(mask&(std::uint64_t(1)<<index)))vertex(index);
                result.indices[result.indexCount++]=decoded[index];
            }
        }
    }
    return result;
}

// Immutable source geometry only. Lighting, reflection direction/sphere UV,
// material alpha, scroll and unit-vector input are evaluated by the GPU from
// a separately captured draw record, including on cache-capacity misses.
inline void PrepareNativeSolidStripVertices(const VkSolidStripJob& job,VkVertex* output)
{
    const auto& strip=*job.draw->strip;
    for(std::size_t ordinal=0;ordinal<job.count;++ordinal) {
        const auto index=job.sourceOrder[ordinal];const auto packed=strip.colors[index];
        auto& vertex=output[job.destination+ordinal];
        vertex={{{strip.positions[index][0],strip.positions[index][1],strip.positions[index][2],1.0f}},
            {{strip.textureCoordinates[index][0],strip.textureCoordinates[index][1],1.0f}},
            {{static_cast<float>(packed&31u)/16.0f,static_cast<float>((packed>>5)&31u)/16.0f,
              static_cast<float>((packed>>10)&31u)/16.0f,1.0f}},job.lod,job.glyphBoundsIndex};
        // PAL1B4AF8..1B4B08 writes damage coverage to packed bit15.
        // VIF V4_5 expands that W to0/128: native GS colour units are0/1.
        // Preserve this only for the original unlit SCUFFS stream; lit
        // materials and source RGBA retain their independent alpha owners.
        if(NativePackedDamageCoverage(job))
            vertex.color[3]=(packed&0x8000u)?1.0f:0.0f;
        if(!strip.sourceColors.empty())for(std::size_t channel=0;channel<4;++channel)
            vertex.color[channel]=static_cast<float>(strip.sourceColors[index][channel])/255.0f;
        if(index<strip.normals.size())vertex.normal=strip.normals[index];
        for(const auto value:vertex.position)
            if(!std::isfinite(value))throw std::runtime_error("Nonfinite original vertex position");
        for(const auto value:vertex.uvq)
            if(!std::isfinite(value))throw std::runtime_error("Nonfinite original texture coordinate");
        for(const auto value:vertex.normal)
            if(!std::isfinite(value))throw std::runtime_error("Nonfinite original vertex normal");
    }
}

// Only topology/strip metadata remain in the key. Exact source bytes below
// invalidate position/normal/UV/color changes, including live animation and
// address reuse after unload. All passes share raw geometry, never final RGB.
struct VkResidentGeometryKey {
    std::array<std::uint32_t,3> words{};
    bool operator==(const VkResidentGeometryKey& other) const noexcept {return words==other.words;}
};

inline bool NativeResidentGeometryKey(const VkSolidStripJob& job,VkResidentGeometryKey& key)
{
    key.words[0]=job.lineTopology ? 1u:0u;
    // Packed SCUFFS coverage is a raw-vertex input only for the unlit pass.
    // A lit/reflection use of this same strip must retain its own payload.
    if(NativePackedDamageCoverage(job))key.words[0]|=2u;
    std::memcpy(&key.words[1],job.lod.data()+1,sizeof(float));
    key.words[2]=job.glyphBoundsIndex;
    return true;
}

// Frame-owned immutable inputs share the existing fenced vertex/fragment
// SSBO. Its offsets never enter resident geometry. Each decoded material is
// snapshotted once per frame; FE and IG variants retain their actual tables.
class VkNativeFrameShading {
    using Record=std::array<std::array<float,4>,20>;
    using Key=std::array<std::uint32_t,80>;
    // nativeShade/nativeLitColor consume exactly these flag bits. Clipping,
    // topology and other packet flags retain their original draw owners;
    // they cannot distinguish identical GPU lighting/material records.
    static constexpr std::uint32_t shadingFlags=0xc4u;
    struct Input {
        const EditorMarkerLightMaterial* material{};
        std::uint32_t flags{},mode{},index{};
        float alpha{},pcBrightness{},pcHot{};
        std::array<float,2> scroll{};
        std::array<float,4> unit{};
        std::array<float,4> sourceCourseFog{};
        std::array<float,16> coefficients{};
        const SceneLightContext* context{};
        const EditorMarkerSolidGeometry* fractureGeometry{};
        std::int32_t fractureTexture{-1};
        bool valid{};
        bool Matches(const VkSolidStripJob& job,std::uint32_t requestedMode) const noexcept {
            const auto& draw=*job.draw;
            if(!valid || flags!=(draw.drawFlags&shadingFlags) || mode!=requestedMode ||
                std::memcmp(&alpha,&draw.alphaScale,sizeof(alpha)) ||
                std::memcmp(&pcBrightness,&draw.pcSurfaceBrightness,sizeof(pcBrightness)) ||
                std::memcmp(&pcHot,&draw.pcHotSpecular,sizeof(pcHot)) ||
                std::memcmp(scroll.data(),job.scroll.data(),sizeof(scroll)) ||
                std::memcmp(unit.data(),eUnitVector4,sizeof(unit)) || sourceCourseFog!=draw.sourceCourseFog)return false;
            if(draw.pcWindowFracture && (fractureGeometry!=(draw.model && draw.model->solid?
                draw.model->solid->geometry:nullptr) || !draw.strip || fractureTexture!=draw.strip->textureIndex))return false;
            if(!(job.reflection || (draw.drawFlags&0xc0u)))return true;
            if(material!=draw.lightMaterial || !draw.lightMaterial || !draw.Lighting())return false;
            if(std::memcmp(coefficients.data(),draw.lightMaterial->NativeCoefficients(),sizeof(coefficients)))return false;
            if(context==draw.Lighting())return true;
            const auto& light=*draw.Lighting();
            return std::memcmp(context->colorMatrix.data(),light.colorMatrix.data(),sizeof(context->colorMatrix))==0 &&
                std::memcmp(context->directionMatrix.data(),light.directionMatrix.data(),sizeof(context->directionMatrix))==0 &&
                std::memcmp(context->environmentMatrix.data(),light.environmentMatrix.data(),sizeof(context->environmentMatrix))==0 &&
                std::memcmp(context->localEye.data(),light.localEye.data(),sizeof(context->localEye))==0 &&
                context->sourceTrackCarLighting==light.sourceTrackCarLighting &&
                (!light.sourceTrackCarLighting || (context->sourceAmbientSky==light.sourceAmbientSky &&
                    context->sourceAmbientGround==light.sourceAmbientGround && context->sourceAmbientUp==light.sourceAmbientUp));
        }
        void Capture(const VkSolidStripJob& job,std::uint32_t requestedMode,std::uint32_t first) noexcept {
            const auto& draw=*job.draw;
            flags=draw.drawFlags&shadingFlags;mode=requestedMode;alpha=draw.alphaScale;
            pcBrightness=draw.pcSurfaceBrightness;pcHot=draw.pcHotSpecular;
            sourceCourseFog=draw.sourceCourseFog;
            scroll=job.scroll;std::copy_n(eUnitVector4,unit.size(),unit.begin());index=first;
            fractureGeometry=draw.pcWindowFracture && draw.model && draw.model->solid?draw.model->solid->geometry:nullptr;
            fractureTexture=draw.pcWindowFracture && draw.strip?draw.strip->textureIndex:-1;
            if(job.reflection || (draw.drawFlags&0xc0u)) {
                material=draw.lightMaterial;context=draw.Lighting();
                std::copy_n(draw.lightMaterial->NativeCoefficients(),coefficients.size(),coefficients.begin());
            } else {material=nullptr;context=nullptr;}
            valid=true;
        }
    };
    struct RecordSlot {
        std::uint64_t hash{};
        std::uint32_t first{};
    };
public:
    void Clear() {
        materials_.clear();recordCount_=0;lastIndex_=0;
        std::fill(records_.begin(),records_.end(),RecordSlot{});
        for(auto& input:inputs_) {input.valid=false;input.context=nullptr;}
        lastInput_=inputs_.size();
    }
    std::uint32_t Capture(const VkSolidStripJob& job,std::vector<std::array<float,4>>& data) {
        const auto& draw=*job.draw;
        // Raw resident vertices retain authored alpha, UVQ and homogeneous
        // W=1, including packed SCUFFS coverage. When shading returns those
        // exact inputs, avoid both the frame record and its GPU loads.
        static constexpr std::array<float,4> homogeneousOrigin{{0,0,0,1}};
        if(!job.reflection && !draw.pcWindowFracture && !(draw.lightMaterial && draw.lightMaterial->nativePcPaint) &&
            (draw.drawFlags&0xc0u)==0 && draw.alphaScale==1.0f &&
            job.scroll[0]==0.0f && job.scroll[1]==0.0f &&
            std::memcmp(eUnitVector4,homogeneousOrigin.data(),sizeof(eUnitVector4))==0 && draw.sourceCourseFog[3]==0)return 0;
        const bool pcPaint=draw.lightMaterial && draw.lightMaterial->nativePcPaint;
        const auto sourceMethod=pcPaint?draw.lightMaterial->nativePcPaint:0;
        const auto mode=(job.reflection ? 1u:0u)|(job.targetSample ? 2u:0u)|(pcPaint?(job.reflection?8u:4u):0u)|
            (sourceMethod==2?16u:0u)|((sourceMethod>=3||NativePackedDamageCoverage(job))?32u:0u)|(draw.pcWindowFracture?64u:0u)|
            (pcPaint && draw.lightMaterial->nativeDomain==EditorMarkerLightMaterialDomain::InGame?128u:0u)|
            (draw.sourceCourseFog[3]>0.0f?256u:0u)|
            (draw.sourceCourseFog[3]>0.0f && draw.kind==EcstasyDrawKind::SolidSpecularStrip?512u:0u)|
            (pcPaint && sourceMethod<3 && draw.lightMaterial->nativeDomain==EditorMarkerLightMaterialDomain::InGame &&
                draw.Lighting() && draw.Lighting()->sourceTrackCarLighting?1024u:0u);
        // Strips of the same model reference one immutable captured light
        // context. Distinct captures can still share a record when their
        // consumed values match. All input references expire at Clear().
        if(lastInput_<inputs_.size() && inputs_[lastInput_].Matches(job,mode))return inputs_[lastInput_].index;
        const auto inputSlot=InputSlot(job,mode);
        if(inputs_[inputSlot].Matches(job,mode)) {
            lastInput_=inputSlot;return inputs_[inputSlot].index;
        }
        const auto remember=[&](std::uint32_t first) {
            inputs_[inputSlot].Capture(job,mode,first);lastInput_=inputSlot;return first;
        };
        Record record{};
        const auto finite=[](float value) {
            if(!std::isfinite(value))throw std::runtime_error("Native GPU shading input is nonfinite");
        };
        finite(draw.alphaScale);for(const auto value:job.scroll)finite(value);
        record[19]=draw.sourceCourseFog;for(const auto value:record[19])finite(value);
        // The source fog colour is supplied exactly once by the base pass.
        // Split native environment/highlight contributions only attenuate.
        if(job.reflection || draw.kind==EcstasyDrawKind::SolidSpecularStrip)
            record[19][0]=record[19][1]=record[19][2]=0.0f;
        record[1]={{draw.alphaScale,job.scroll[0],job.scroll[1],draw.pcSurfaceBrightness}};
        for(std::size_t axis=0;axis<4;++axis) {finite(eUnitVector4[axis]);record[2][axis]=eUnitVector4[axis];}
        std::uint32_t materialIndex=0;
        if(job.reflection || (draw.drawFlags&0xc0u)) {
            Require(draw.Lighting() && draw.lightMaterial,"Native GPU shading lost its immutable inputs");
            const auto& context=*draw.Lighting();
            materialIndex=Material(*draw.lightMaterial,data);
            record[3]=context.localEye;
            for(std::size_t column=0;column<4;++column) {
                std::copy_n(context.directionMatrix.data()+column*4,4,record[4+column].data());
                std::copy_n(context.environmentMatrix.data()+column*4,4,record[8+column].data());
            }
            // Products are constant for this draw; per-vertex dot products,
            // normalization, response lookup, accumulation and quantization
            // remain on the GPU in the original precise arithmetic order.
            const auto lighting=PrepareNativeVertexLighting(context,*draw.lightMaterial,draw.drawFlags);
            record[12]=lighting.ambient;
            for(std::size_t light=0;light<3;++light)for(std::size_t axis=0;axis<4;++axis) {
                record[13+light][axis]=lighting.diffuse[axis][light];
                record[16+light][axis]=lighting.specular[axis][light];
            }
            if(pcPaint)for(std::size_t axis=0;axis<3;++axis)
                record[13+axis][3]=context.colorMatrix[axis]/255.0f;
            if(mode&1024u) {
                // PC source base shading has no PAL RGB-specular sum.
                // Reuse those three unused rows; the record remains320B
                // and every stock/FE record retains its original layout.
                record[16]=context.sourceAmbientSky;record[17]=context.sourceAmbientGround;
                record[18]=context.sourceAmbientUp;
            }
            for(std::size_t at=3;at<record.size();++at)for(const auto value:record[at])finite(value);
        }
        if(draw.pcWindowFracture) {
            // Intact PC glass can use a padded colour-atlas rectangle, even
            // overlapping/mirrored on both halves of one physical pane.
            // Project the full fracture once across that pane. Resident ST
            // remains the original intact atlas coordinate stream.
            Require(!job.reflection && draw.model && draw.model->solid && draw.model->solid->geometry && draw.strip,
                "PC fracture UVs have no canonical solid owner");
            const auto& geometry=*draw.model->solid->geometry;
            const auto texture=draw.strip->textureIndex;
            Require(texture>=0 && static_cast<std::size_t>(texture)<geometry.textures.size(),
                "PC fracture UVs lost their original pane binding");
            const auto key=geometry.textures[static_cast<std::size_t>(texture)].key;
            constexpr std::array<std::uint32_t,6> panes{{0x7b220ddfu,0x1b0763a0u,0xe7e4ef49u,
                0x4cdebfcau,0x60f8b13cu,0x0ab88f5du}};
            const auto part=std::find(panes.begin(),panes.end(),key);
            Require(part!=panes.end(),"PC fracture has no original pane identity");
            // Measured original BMWM5 windshield: U along +Y, rear -Y;
            // both side windows U along -X. All six use V along -Z.
            // Constant-ST headlamp strips in the stock front binding are
            // not used to derive these directions (see source evidence).
            record[9]=key==panes[0]?std::array<float,4>{{0,1,0,0}}:
                key==panes[1]?std::array<float,4>{{0,-1,0,0}}:std::array<float,4>{{-1,0,0,0}};
            record[10]={{0,0,-1,0}};
            std::array<float,2> minimum{{std::numeric_limits<float>::infinity(),std::numeric_limits<float>::infinity()}};
            auto maximum=minimum;for(auto& value:maximum)value=-value;
            for(const auto& strip:geometry.strips) {
                if(strip.textureIndex<0)continue;
                Require(static_cast<std::size_t>(strip.textureIndex)<geometry.textures.size(),
                    "PC fracture pane has an invalid strip texture");
                if(geometry.textures[static_cast<std::size_t>(strip.textureIndex)].key!=key)continue;
                for(const auto& position:strip.positions) {
                    for(const auto value:position)finite(value);
                    const float uv[]{position[0]*record[9][0]+position[1]*record[9][1],-position[2]};
                    for(std::size_t axis=0;axis<2;++axis) {
                        minimum[axis]=std::min(minimum[axis],uv[axis]);maximum[axis]=std::max(maximum[axis],uv[axis]);
                    }
                }
            }
            // Environment rows8..11 are read only by reflection modes1/8;
            // neither is active for the fracture-only mode64. Retain the
            // existing material rows; source course fog has a separate tail.
            for(std::size_t axis=0;axis<2;++axis) {
                const float span=maximum[axis]-minimum[axis];
                Require(std::isfinite(minimum[axis]) && std::isfinite(span) && span>0.0f,
                    "PC fracture pane has a degenerate UV domain");
                record[8][axis]=minimum[axis];record[8][axis+2]=1.0f/span;finite(record[8][axis+2]);
            }
        }
        const auto consumedFlags=draw.drawFlags&shadingFlags;
        std::memcpy(&record[0][0],&consumedFlags,sizeof(consumedFlags));
        std::memcpy(&record[0][1],&mode,sizeof(mode));
        std::memcpy(&record[0][2],&materialIndex,sizeof(materialIndex));
        record[0][3]=draw.pcHotSpecular;
        Key key{};
        static_assert(sizeof(record)==sizeof(key),"Native shading record packing changed");
        std::memcpy(key.data(),record.data(),sizeof(record));
        if(lastIndex_ && key==lastKey_)return remember(lastIndex_);
        const auto hash=RecordHash(key);
        if(!records_.empty()) {
            auto slot=static_cast<std::size_t>(hash)&(records_.size()-1);
            while(records_[slot].hash) {
                const auto& entry=records_[slot];
                // Hash collisions never establish equality. The retained
                // frame table supplies all 320 exact bytes without a second
                // large key allocation or a pointer tree rebuilt each frame.
                if(entry.hash==hash && std::memcmp(data.data()+entry.first,record.data(),sizeof(record))==0) {
                    lastKey_=key;lastIndex_=entry.first;return remember(lastIndex_);
                }
                slot=(slot+1)&(records_.size()-1);
            }
        }
        Require(data.size()<=UINT32_MAX-record.size(),"Native GPU shading table exceeds32-bit addressing");
        ReserveRecord();
        const auto first=static_cast<std::uint32_t>(data.size());
        data.insert(data.end(),record.begin(),record.end());
        auto slot=static_cast<std::size_t>(hash)&(records_.size()-1);
        while(records_[slot].hash)slot=(slot+1)&(records_.size()-1);
        records_[slot]={hash,first};++recordCount_;
        lastKey_=key;lastIndex_=first;return remember(first);
    }
private:
    std::size_t InputSlot(const VkSolidStripJob& job,std::uint32_t mode) const noexcept {
        const auto& draw=*job.draw;
        const auto bits=[](float value) {std::uint32_t result;std::memcpy(&result,&value,sizeof(result));return result;};
        auto hash=static_cast<std::uint64_t>(reinterpret_cast<std::uintptr_t>(draw.lightMaterial));
        hash=(hash>>4)^(hash>>20)^(draw.drawFlags&shadingFlags)^(static_cast<std::uint64_t>(mode)<<16);
        hash=(hash^bits(draw.alphaScale))*1099511628211ull;
        hash=(hash^bits(job.scroll[0]))*1099511628211ull;
        if(draw.pcWindowFracture) {
            const auto* geometry=draw.model && draw.model->solid?draw.model->solid->geometry:nullptr;
            hash=(hash^reinterpret_cast<std::uintptr_t>(geometry))*1099511628211ull;
            hash=(hash^static_cast<std::uint32_t>(draw.strip?draw.strip->textureIndex:-1))*1099511628211ull;
        }
        if((job.reflection || (draw.drawFlags&0xc0u)) && draw.Lighting()) {
            hash=(hash^bits(draw.Lighting()->localEye[0]))*1099511628211ull;
            hash=(hash^bits(draw.Lighting()->localEye[2]))*1099511628211ull;
        }
        return static_cast<std::size_t>(hash^(hash>>32))&(inputs_.size()-1);
    }
    static std::uint64_t RecordHash(const Key& key) noexcept {
        std::uint64_t first=1469598103934665603ull,second=1099511628211ull;
        for(std::size_t index=0;index<key.size();index+=2) {
            first=(first^key[index])*1099511628211ull;
            second=(second^key[index+1])*1099511628211ull;
        }
        const auto hash=first^(second+(first<<6)+(first>>2));
        return hash ? hash:1u;
    }
    void ReserveRecord() {
        if(recordCount_<records_.size()/2)return;
        std::vector<RecordSlot> next(std::max<std::size_t>(128,records_.size()*2));
        for(const auto& entry:records_)if(entry.hash) {
            auto slot=static_cast<std::size_t>(entry.hash)&(next.size()-1);
            while(next[slot].hash)slot=(slot+1)&(next.size()-1);
            next[slot]=entry;
        }
        records_.swap(next);
    }
    std::uint32_t Material(const EditorMarkerLightMaterial& material,std::vector<std::array<float,4>>& data) {
        const auto found=materials_.find(&material);if(found!=materials_.end())return found->second;
        constexpr std::size_t tableVectors=(EditorMarkerLightMaterial::kNativeResponseSamples+3)/4;
        constexpr std::size_t materialVectors=5+2*tableVectors;
        static_assert(EditorMarkerLightMaterial::kNativeResponseSamples==1025 && tableVectors==257,
            "Native GPU response-table addressing differs from the authored material");
        Require(data.size()<=UINT32_MAX-materialVectors,"Native GPU material table exceeds32-bit addressing");
        const auto first=static_cast<std::uint32_t>(data.size());
        data.resize(data.size()+materialVectors);
        const auto* coefficients=material.NativeCoefficients();
        for(std::size_t index=0;index<16;++index) {
            if(!std::isfinite(coefficients[index]))throw std::runtime_error("Native GPU material coefficient is nonfinite");
            data[first+index/4][index%4]=coefficients[index];
        }
        data[first+4][0]=material.nativeSpecularReady ? 1.0f:0.0f;
        if(material.nativeSpecularReady)for(std::size_t table=0;table<2;++table)
            for(std::size_t index=0;index<EditorMarkerLightMaterial::kNativeResponseSamples;++index) {
                const auto value=material.nativeSpecularResponse[table][index];
                if(!std::isfinite(value))throw std::runtime_error("Native GPU specular response sample is nonfinite");
                data[first+5+table*tableVectors+index/4][index%4]=value;
            }
        materials_.emplace(&material,first);return first;
    }
    std::unordered_map<const EditorMarkerLightMaterial*,std::uint32_t> materials_;
    std::vector<RecordSlot> records_;
    std::size_t recordCount_{};
    std::array<Input,256> inputs_{};
    std::size_t lastInput_{inputs_.size()};
    Key lastKey_{};
    std::uint32_t lastIndex_{};
};

struct VkResidentGeometrySnapshot {
    std::size_t count{},normalCount{},sourceColorCount{},uniqueCount{},triangleCount{},topologyCount{};
    std::uint64_t disableMask{},topologyMask{};
    std::array<std::array<float,3>,48> positions{},normals{};
    std::array<std::array<float,2>,48> coordinates{};
    std::array<std::uint16_t,48> colors{};
    std::array<std::array<std::uint8_t,4>,48> sourceColors{};
    std::array<std::uint8_t,48> unique{};
    std::array<std::uint8_t,138> triangles{};
    VkSolidTopology topology;
    VkSolidTopology lineTopology;
    std::unique_ptr<std::array<VkTrackUv,48>> trackUv;

    bool Matches(const EditorMarkerSolidGeometry::Strip& strip) const {
        if(count!=strip.positions.size() || normalCount!=strip.normals.size() || sourceColorCount!=strip.sourceColors.size() ||
            uniqueCount!=strip.nativeUniqueOrder.size() || triangleCount!=strip.nativeTriangleOrder.size() ||
            topologyCount!=strip.nativeTopologyCount || disableMask!=strip.drawDisableMask ||
            topologyMask!=strip.nativeTopologyMask)return false;
        const auto equal=[&](const void* a,const void* b,std::size_t bytes) {
            return !bytes || std::memcmp(a,b,bytes)==0;
        };
        if(bool(trackUv)!=bool(strip.pcTrack) || (strip.pcTrack &&
            (strip.pcTrack->extraUv.size()!=count ||
             !equal(trackUv->data(),strip.pcTrack->extraUv.data(),count*sizeof(VkTrackUv)))))return false;
        return equal(positions.data(),strip.positions.data(),count*sizeof(positions[0])) &&
            equal(coordinates.data(),strip.textureCoordinates.data(),count*sizeof(coordinates[0])) &&
            equal(colors.data(),strip.colors.data(),count*sizeof(colors[0])) &&
            equal(sourceColors.data(),strip.sourceColors.data(),sourceColorCount*sizeof(sourceColors[0])) &&
            equal(normals.data(),strip.normals.data(),std::min<std::size_t>(normalCount,48)*sizeof(normals[0])) &&
            equal(unique.data(),strip.nativeUniqueOrder.data(),uniqueCount) &&
            equal(triangles.data(),strip.nativeTriangleOrder.data(),triangleCount);
    }
    void Capture(const EditorMarkerSolidGeometry::Strip& strip) {
        const auto cooked=DecodeNativeSolidTopology(strip);
        const auto cookedLines=DecodeNativeSolidTopology(strip,true);
        count=strip.positions.size();normalCount=strip.normals.size();sourceColorCount=strip.sourceColors.size();
        uniqueCount=strip.nativeUniqueOrder.size();triangleCount=strip.nativeTriangleOrder.size();
        topologyCount=strip.nativeTopologyCount;disableMask=strip.drawDisableMask;topologyMask=strip.nativeTopologyMask;
        const auto copy=[](void* to,const void* from,std::size_t bytes) {if(bytes)std::memcpy(to,from,bytes);};
        copy(positions.data(),strip.positions.data(),count*sizeof(positions[0]));
        copy(coordinates.data(),strip.textureCoordinates.data(),count*sizeof(coordinates[0]));
        copy(colors.data(),strip.colors.data(),count*sizeof(colors[0]));
        copy(sourceColors.data(),strip.sourceColors.data(),sourceColorCount*sizeof(sourceColors[0]));
        copy(normals.data(),strip.normals.data(),std::min<std::size_t>(normalCount,48)*sizeof(normals[0]));
        copy(unique.data(),strip.nativeUniqueOrder.data(),uniqueCount);
        copy(triangles.data(),strip.nativeTriangleOrder.data(),triangleCount);
        if(strip.pcTrack) {
            Require(strip.pcTrack->extraUv.size()==count,"Resident source UV extent differs from original vertices");
            if(!trackUv)trackUv=std::make_unique<std::array<VkTrackUv,48>>();
            copy(trackUv->data(),strip.pcTrack->extraUv.data(),count*sizeof(VkTrackUv));
        }else trackUv.reset();
        topology=cooked;lineTopology=cookedLines;
    }
};

// A warm lookup needs revision/variant metadata, not the multi-KiB snapshot.
// Stable dense slots keep that hot working set contiguous. Exact byte/topology
// validation remains in the separately retained cold snapshot for revision=0.
struct VkResidentGeometrySource {
    std::uint64_t vertexRevision{};
    const EditorMarkerSolidGeometry::Strip* token{};
    const EditorMarkerSolidGeometry::PcTrackStrip* trackToken{};
    std::uint64_t validatedGather{},generation{},queuedValidationGather{};
    std::size_t queuedValidation{};
    std::array<std::uint32_t,4> variants{};
    std::size_t variantCount{};
    bool unversioned{};
    std::unique_ptr<VkResidentGeometrySnapshot> snapshot;
    bool Matches(const EditorMarkerSolidGeometry::Strip& strip) const {
        return snapshot && snapshot->Matches(strip);
    }
    void Capture(const EditorMarkerSolidGeometry::Strip& strip) {
        if(!snapshot)snapshot=std::make_unique<VkResidentGeometrySnapshot>();
        snapshot->Capture(strip);++generation;
    }
    void Reset() noexcept {
        auto retained=std::move(snapshot);*this={};snapshot=std::move(retained);
    }
};
static_assert(sizeof(VkResidentGeometrySource)<=128,"Resident source headers must remain compact");

struct VkResidentGeometryPayload {
    std::array<VkVertex,48> shadow{};
    std::array<std::uint32_t,138> indices{};
    std::unique_ptr<std::array<VkTrackUv,48>> trackUv;
};

// Dense headers, separate cold vertex/index payloads. A resident hit walks
// adjacent cache metadata rather than separately allocated 3 KiB objects.
// GPU slot bytes and exact source indices remain unchanged.
struct VkResidentGeometryEntry {
    const EditorMarkerSolidGeometry::Strip* source{};
    std::uint64_t sourceGeneration{},lastGather{},indexToken{};
    std::uint32_t previous{UINT32_MAX},next{UINT32_MAX};
    VkResidentGeometryKey key;
    std::uint32_t slot{};
    std::uint16_t indexCount{};
    std::uint8_t count{};
    bool prepared{},uploaded{},indicesUploaded{},trackUvUploaded{};
    std::uint64_t fixedIndexGather{};
    std::unique_ptr<VkResidentGeometryPayload> payload;
    void Reset() noexcept {
        // Recycled GPU slots also reuse their CPU allocation. Stale payload
        // bytes cannot be used until the normal preparation/upload flags pass.
        auto retained=std::move(payload);*this={};payload=std::move(retained);
    }
};
static_assert(sizeof(VkResidentGeometryEntry)<=128,"Resident geometry metadata must fit in two cache lines");

class VkResidentGeometryCache {
    struct Validation {
        const VkResidentGeometrySource* source{};
        const EditorMarkerSolidGeometry::Strip* token{};
        bool matches{};
    };
public:
    static constexpr std::size_t VerticesPerSlot=48;
    static constexpr std::size_t SlotBytes=VerticesPerSlot*sizeof(VkVertex);
    static constexpr std::uint32_t IndicesPerSlot=std::tuple_size_v<decltype(VkResidentGeometryPayload::indices)>;

    void Configure(std::size_t count) {
        Require(entries_.empty(),"Resident geometry capacity cannot change while entries exist");
        entries_.resize(count);free_.reserve(count);
        for(std::size_t at=count;at;--at)free_.push_back(static_cast<std::uint32_t>(at-1));
        // At most one uncommitted source can exist in Acquire in addition to
        // the sources with actual resident variants. Never relocate a header
        // while a frame cache or parallel validation borrows it.
        sourceSlots_.resize(count+1);freeSources_.reserve(count+1);
        for(std::size_t at=count+1;at;--at)freeSources_.push_back(static_cast<std::uint32_t>(at-1));
        std::size_t indexCapacity=128;
        while(indexCapacity<(count+1)*2)indexCapacity*=2;
        sourceIndex_.resize(indexCapacity);
    }
    std::size_t Capacity() const noexcept {return entries_.size();}
    std::uint32_t FixedIndexCount() const noexcept {
        return static_cast<std::uint32_t>(Capacity())*IndicesPerSlot;
    }
    std::size_t Size() const noexcept {return liveEntries_;}
    const std::vector<std::uint32_t>& Active() const noexcept {return active_;}
    VkResidentGeometryEntry& Entry(std::uint32_t slot) {return entries_.at(slot);}
    void Begin(std::uint64_t gather) {
        // These entries and shadows are CPU-owned. A fully cached frame can
        // prepare them while the GPU reads the separate native buffers; the
        // presenter still waits before any GPU allocation, upload or reuse.
        // No current-Gather slot is recycled, even under cache pressure.
        if(gather<=gather_) {
            std::fill(sourceIndex_.begin(),sourceIndex_.end(),SourceIndex{});sourceCount_=unversionedSources_=0;
            oldest_=newest_=UINT32_MAX;liveEntries_=0;free_.clear();
            freeSources_.clear();
            for(std::size_t at=sourceSlots_.size();at;--at) {
                sourceSlots_[at-1].Reset();freeSources_.push_back(static_cast<std::uint32_t>(at-1));
            }
            for(std::size_t at=entries_.size();at;--at) {
                entries_[at-1].Reset();free_.push_back(static_cast<std::uint32_t>(at-1));
            }
        }
        gather_=gather;active_.clear();frameEntries_.fill(nullptr);frameSources_.fill(nullptr);
        validations_.clear();validationsReady_=false;
        while(oldest_!=UINT32_MAX && gather_-entries_[oldest_].lastGather>600)
            Evict(oldest_);
    }
    std::size_t PreparedValidationCount() const noexcept {return validationsReady_ ? validations_.size():0;}
    void ValidateSources(const std::vector<EcstasyDrawCommand>& commands,unsigned workers) {
        if(workers<2 || commands.size()<1024 || !unversionedSources_)return;
        // Resolve and deduplicate all borrowed sources on the owner. The
        // workers only compare immutable bytes with separate result slots;
        // they never insert/erase cache entries or publish a generation.
        for(const auto& draw:commands) {
            if(draw.kind!=EcstasyDrawKind::SolidStrip && draw.kind!=EcstasyDrawKind::SolidReflectionStrip &&
                draw.kind!=EcstasyDrawKind::SolidSpecularStrip)continue;
            const auto* token=draw.strip;
            if(!token || token->nativeVertexRevision)continue;
            // Malformed or cropped-out commands keep their existing Gather
            // validation point. Do not add a failure for a draw that would
            // never reach Acquire after its authored scissor is applied.
            const auto count=token->positions.size();
            if(count>48 || token->textureCoordinates.size()!=count || token->colors.size()!=count)continue;
            auto* source=FindSource(token);
            if(!source || source->validatedGather==gather_ || source->queuedValidationGather==gather_)continue;
            const auto index=validations_.size();validations_.push_back({source,token,false});
            source->queuedValidation=index;source->queuedValidationGather=gather_;
        }
        if(validations_.size()<512)return;
        RunNativeSceneJobs(validations_.size(),[&](std::size_t index) {
            auto& validation=validations_[index];
            validation.matches=validation.source->generation && validation.source->Matches(*validation.token);
        },512,workers);
        // RunNativeSceneJobs drains every reader, including its exception
        // path, before the owner can evict a snapshot or unwind the frame.
        validationsReady_=true;
    }
    VkResidentGeometryEntry* Acquire(VkSolidStripJob& job,bool& prepare) {
        prepare=false;VkResidentGeometryKey key;
        if(!Capacity() || !NativeResidentGeometryKey(job,key))return nullptr;
        const auto* token=job.draw->strip;
        const auto identity=reinterpret_cast<std::uintptr_t>(token);
        const auto hash=(identity>>4)^(identity>>12)^(identity>>20)^
            (static_cast<std::size_t>(key.words[1])*0x9e3779b9u)^key.words[0]^key.words[2];
        auto& cached=frameEntries_[hash&(frameEntries_.size()-1)];
        // Only an acquired current-Gather entry enters this table. It has
        // already passed source revision or byte validation and is
        // protected against eviction until this Gather finishes. This skips
        // repeated map/variant traversal for another pass of the same strip,
        // not the validation at its first use in each frame.
        if(cached && cached->source==token && cached->key==key) {
            job.count=cached->count;Touch(*cached);return cached;
        }
        auto* resolved=FindSource(token);
        if(!resolved) {
            if(free_.empty() && oldest_!=UINT32_MAX && entries_[oldest_].lastGather==gather_) {
                return nullptr;
            }
            if(freeSources_.empty())return nullptr;
            const auto sourceSlot=freeSources_.back();
            resolved=&sourceSlots_[sourceSlot];
            const auto index=FindSourcePosition(token);
            sourceIndex_[index]={token,sourceSlot};++sourceCount_;freeSources_.pop_back();
            resolved->token=token;FrameSource(token)=resolved;
        }
        auto& source=*resolved;
        if(source.validatedGather!=gather_) {
            const auto revision=token->nativeVertexRevision;
            const bool compared=validationsReady_ && source.queuedValidationGather==gather_;
            const bool sameRevision=revision!=0 && revision==source.vertexRevision &&
                source.trackToken==token->pcTrack.get();
            const bool matches=sameRevision ||
                (compared ? validations_[source.queuedValidation].matches:source.generation && source.Matches(*token));
            if(!matches)source.Capture(*token);
            const bool unversioned=revision==0;
            if(unversioned!=source.unversioned) {
                if(unversioned)++unversionedSources_;else --unversionedSources_;
                source.unversioned=unversioned;
            }
            source.vertexRevision=revision;
            source.trackToken=token->pcTrack.get();
            source.validatedGather=gather_;
        }
        for(std::size_t at=0;at<source.variantCount;++at) {
            auto& entry=entries_[source.variants[at]];
            if(entry.sourceGeneration==source.generation && entry.key==key) {
                job.count=entry.count;prepare=!entry.prepared && entry.lastGather!=gather_;
                if(prepare)job.sourceOrder=(job.lineTopology ? source.snapshot->lineTopology:source.snapshot->topology).sourceOrder;
                Touch(entry);cached=&entry;return &entry;
            }
        }
        const auto& topology=job.lineTopology ? source.snapshot->lineTopology:source.snapshot->topology;
        job.count=topology.count;
        if(!job.count) {
            if(!source.variantCount)ForgetSource(token);
            return nullptr;
        }
        job.sourceOrder=topology.sourceOrder;
        if(source.variantCount==source.variants.size()) {
            auto victim=source.variants[0];
            for(std::size_t at=1;at<source.variantCount;++at)
                if(entries_[source.variants[at]].lastGather<entries_[victim].lastGather)victim=source.variants[at];
            if(entries_[victim].lastGather==gather_) {return nullptr;}
            // A changed strip metadata value needs new vertex bytes, not
            // a new allocation or a new identity for identical GPU indices.
            // This variant has not been referenced by this Gather. Its CPU
            // shadow can be prepared without invalidating a current shade
            // copy; native-buffer writes remain behind the preceding fence.
            auto& entry=entries_[victim];
            const auto first=entry.slot*static_cast<std::uint32_t>(VerticesPerSlot);
            bool sameIndices=entry.indexCount==topology.indexCount;
            for(std::size_t index=0;sameIndices && index<topology.indexCount;++index)
                sameIndices=entry.payload->indices[index]==first+topology.indices[index];
            if(!sameIndices)Require(nextIndexToken_!=std::numeric_limits<std::uint64_t>::max(),
                "Native geometry index token exhausted");
            entry.sourceGeneration=source.generation;entry.key=key;entry.count=job.count;
            if(!sameIndices) {
                entry.indexCount=static_cast<std::uint16_t>(topology.indexCount);entry.indexToken=++nextIndexToken_;
                entry.indicesUploaded=false;
                for(std::size_t index=0;index<entry.indexCount;++index)
                    entry.payload->indices[index]=first+topology.indices[index];

            }
            entry.prepared=false;entry.uploaded=false;entry.trackUvUploaded=false;
            Touch(entry);prepare=true;cached=&entry;return &entry;
        }
        if(free_.empty()) {
            if(oldest_==UINT32_MAX || entries_[oldest_].lastGather==gather_) {
                if(!source.variantCount)ForgetSource(token);
                return nullptr;
            }
            Evict(oldest_);
        }
        const auto slot=free_.back();free_.pop_back();
        auto& entry=entries_[slot];
        if(!entry.payload)entry.payload=std::make_unique<VkResidentGeometryPayload>();
        entry.source=token;entry.sourceGeneration=source.generation;entry.key=key;
        entry.slot=slot;entry.count=job.count;
        Require(nextIndexToken_!=std::numeric_limits<std::uint64_t>::max(),"Native geometry index token exhausted");
        entry.indexToken=++nextIndexToken_;entry.indexCount=static_cast<std::uint16_t>(topology.indexCount);
        const auto first=slot*static_cast<std::uint32_t>(VerticesPerSlot);
        for(std::size_t index=0;index<entry.indexCount;++index)entry.payload->indices[index]=first+topology.indices[index];
        LinkNewest(entry);
        source.variants[source.variantCount++]=slot;
        Touch(entry);prepare=true;cached=&entry;return &entry;
    }
    void CompletePreparation() {
        for(const auto slot:active_)entries_[slot].prepared=true;
    }
    void RemapViewTopology(const VkResidentGeometryEntry& entry,VkSolidTopology& selected,bool lines) {
        // A per-view source-owner mask only removes draw kicks. Keep the
        // immutable full strip's vertex/extra-UV order in its resident slot,
        // and translate the selected view's indices into that same order.
        // Acquire already validated this source once for the current Gather.
        const auto* source=FindSource(entry.source);
        Require(source && source->validatedGather==gather_ && source->generation==entry.sourceGeneration && source->snapshot,
            "View topology lost its validated resident source owner");
        const auto& topology=lines ? source->snapshot->lineTopology:source->snapshot->topology;
        Require(topology.count==entry.count,"View topology differs from its resident vertex extent");
        std::array<std::uint8_t,48> ordinals;ordinals.fill(UINT8_MAX);
        for(std::size_t index=0;index<topology.count;++index)ordinals[topology.sourceOrder[index]]=static_cast<std::uint8_t>(index);
        for(std::size_t index=0;index<selected.indexCount;++index) {
            const auto original=selected.sourceOrder[selected.indices[index]];
            Require(ordinals[original]!=UINT8_MAX,"View mask references a vertex absent from the original strip");
            selected.indices[index]=ordinals[original];
        }
    }
    void PublishUploads(const std::vector<std::uint32_t>& slots) {
        for(const auto slot:slots)entries_[slot].uploaded=true;
    }
    void InvalidateUploads() {
        for(auto& entry:entries_)if(entry.source)entry.uploaded=false;
    }
    void InvalidateIndexUploads() {
        for(auto& entry:entries_)if(entry.source)entry.indicesUploaded=false;
    }
    void InvalidateTrackUvUploads() {
        for(auto& entry:entries_)if(entry.source)entry.trackUvUploaded=false;
    }
private:
    struct SourceIndex {
        const EditorMarkerSolidGeometry::Strip* token{};
        std::uint32_t slot{};
    };
    std::size_t SourceHash(const EditorMarkerSolidGeometry::Strip* token) const noexcept {
        const auto identity=reinterpret_cast<std::uintptr_t>(token);
        return ((identity>>4)^(identity>>12)^(identity>>20))&(sourceIndex_.size()-1);
    }
    std::size_t FindSourcePosition(const EditorMarkerSolidGeometry::Strip* token) const noexcept {
        auto at=SourceHash(token);
        while(sourceIndex_[at].token && sourceIndex_[at].token!=token)
            at=(at+1)&(sourceIndex_.size()-1);
        return at;
    }
    VkResidentGeometrySource*& FrameSource(const EditorMarkerSolidGeometry::Strip* token) noexcept {
        const auto identity=reinterpret_cast<std::uintptr_t>(token);
        const auto hash=(identity>>4)^(identity>>12)^(identity>>20);
        return frameSources_[hash&(frameSources_.size()-1)];
    }
    VkResidentGeometrySource* FindSource(const EditorMarkerSolidGeometry::Strip* token) {
        auto& cached=FrameSource(token);
        if(cached && cached->token==token)return cached;
        const auto& found=sourceIndex_[FindSourcePosition(token)];
        if(!found.token)return nullptr;
        cached=&sourceSlots_[found.slot];return cached;
    }
    void ForgetSource(const EditorMarkerSolidGeometry::Strip* token) {
        auto& cached=FrameSource(token);
        if(cached && cached->token==token)cached=nullptr;
        auto hole=FindSourcePosition(token);
        if(!sourceIndex_[hole].token)return;
        const auto slot=sourceIndex_[hole].slot;
        // Close the probe chain rather than accumulating tombstones as cars
        // and tracks are replaced. Occupancy is bounded below one half by the
        // fixed resident-slot budget, so a terminating empty entry exists.
        const auto mask=sourceIndex_.size()-1;
        for(auto at=(hole+1)&mask;sourceIndex_[at].token;at=(at+1)&mask) {
            const auto home=SourceHash(sourceIndex_[at].token);
            if(((hole-home)&mask)<((at-home)&mask)) {
                sourceIndex_[hole]=sourceIndex_[at];hole=at;
            }
        }
        sourceIndex_[hole]={};--sourceCount_;
        auto& source=sourceSlots_[slot];
        if(source.unversioned)--unversionedSources_;
        source.Reset();freeSources_.push_back(slot);
    }
    void LinkNewest(VkResidentGeometryEntry& entry) noexcept {
        entry.previous=newest_;entry.next=UINT32_MAX;
        if(newest_!=UINT32_MAX)entries_[newest_].next=entry.slot;
        else oldest_=entry.slot;
        newest_=entry.slot;++liveEntries_;
    }
    void Unlink(VkResidentGeometryEntry& entry) noexcept {
        if(entry.previous!=UINT32_MAX)entries_[entry.previous].next=entry.next;
        else oldest_=entry.next;
        if(entry.next!=UINT32_MAX)entries_[entry.next].previous=entry.previous;
        else newest_=entry.previous;
        entry.previous=entry.next=UINT32_MAX;--liveEntries_;
    }
    void Touch(VkResidentGeometryEntry& entry) {
        // All uses within this Gather have the same eviction age.
        if(entry.lastGather==gather_)return;
        active_.push_back(entry.slot);entry.lastGather=gather_;
        if(newest_!=entry.slot) {Unlink(entry);LinkNewest(entry);}
    }
    void Evict(std::uint32_t slot) {
        auto& entry=entries_[slot];
        Require(entry.lastGather!=gather_,"Cannot recycle resident geometry referenced by the current frame");
        if(auto* found=FindSource(entry.source)) {
            auto& source=*found;
            for(std::size_t at=0;at<source.variantCount;++at)if(source.variants[at]==slot) {
                source.variants[at]=source.variants[--source.variantCount];break;
            }
            if(!source.variantCount && source.validatedGather!=gather_)ForgetSource(entry.source);
        }
        Unlink(entry);entry.Reset();free_.push_back(slot);
    }
    std::uint64_t gather_{};
    std::uint64_t nextIndexToken_{};
    std::vector<VkResidentGeometryEntry> entries_;
    std::array<VkResidentGeometryEntry*,1024> frameEntries_{};
    std::array<VkResidentGeometrySource*,1024> frameSources_{};
    std::vector<Validation> validations_;
    bool validationsReady_{};
    std::vector<std::uint32_t> free_,active_;
    std::uint32_t oldest_{UINT32_MAX},newest_{UINT32_MAX};
    std::size_t liveEntries_{};
    std::vector<VkResidentGeometrySource> sourceSlots_;
    std::vector<std::uint32_t> freeSources_;
    std::vector<SourceIndex> sourceIndex_;
    std::size_t sourceCount_{},unversionedSources_{};
};

// An index token identifies one immutable sequence of absolute GPU indices.
// Updating vertex bytes in the same slot preserves it only while that exact
// index sequence is unchanged. Tokens are never reassigned to other indices.
// A merged draw is keyed by their exact ordered tokens, not a hash alone.
// The cache retains only tokens and index bytes, never geometry pointers.
struct VkResidentIndexEntry {
    std::vector<std::uint64_t> tokens;
    std::vector<std::uint32_t> shadow;
    std::uint64_t hash{},lastGather{};
    std::uint32_t first{},allocated{};
    bool uploaded{};
};

class VkResidentIndexCache {
public:
    void Configure(std::uint32_t capacity) {
        Require(entries_.empty(),"Resident index capacity cannot change while entries exist");
        capacity_=capacity&~std::uint32_t(63);free_.clear();
        if(capacity_)free_.emplace(0,capacity_);
    }
    std::uint32_t Capacity() const noexcept {return capacity_;}
    std::size_t Size() const noexcept {return entries_.size();}
    const std::vector<VkResidentIndexEntry*>& Active() const noexcept {return active_;}
    void Begin(std::uint64_t gather) {
        if(gather<=gather_) {
            entries_.clear();lookup_.clear();free_.clear();
            if(capacity_)free_.emplace(0,capacity_);
        }
        gather_=gather;active_.clear();
        while(!entries_.empty() && gather_-entries_.front().lastGather>600)Evict(entries_.begin());
    }
    VkResidentIndexEntry* Acquire(const std::vector<const VkResidentGeometryEntry*>& spans,
        std::uint32_t first,std::uint32_t count)
    {
        Require(first<=spans.size() && count<=spans.size()-first,"Resident index spans exceed their frame owner");
        std::uint64_t hash=1469598103934665603ull;std::uint64_t indices=0;
        for(std::size_t at=first;at<static_cast<std::size_t>(first)+count;++at) {
            const auto& span=*spans[at];indices+=span.indexCount;
            hash=(hash^span.indexToken)*1099511628211ull;
        }
        if(!indices || indices>capacity_) {return nullptr;}
        const auto candidates=lookup_.equal_range(hash);
        for(auto found=candidates.first;found!=candidates.second;++found) {
            auto entry=found->second;
            if(entry->tokens.size()!=count)continue;
            bool equal=true;
            for(std::size_t at=0;at<count;++at)
                if(entry->tokens[at]!=spans[first+at]->indexToken) {equal=false;break;}
            if(!equal)continue;
            Touch(entry);return &*entry;
        }
        const auto needed=(static_cast<std::uint32_t>(indices)+63u)&~std::uint32_t(63);
        auto range=Find(needed);
        while(range==free_.end()) {
            if(entries_.empty() || entries_.front().lastGather==gather_) {return nullptr;}
            Evict(entries_.begin());range=Find(needed);
        }
        // Allocate payload before consuming a free range, so allocation
        // failures cannot leave a partially published GPU index entry.
        VkResidentIndexEntry value;value.hash=hash;value.first=range->first;value.allocated=needed;
        value.tokens.reserve(count);value.shadow.reserve(static_cast<std::size_t>(indices));
        for(std::size_t at=first;at<static_cast<std::size_t>(first)+count;++at) {
            const auto& span=*spans[at];value.tokens.push_back(span.indexToken);
            value.shadow.insert(value.shadow.end(),span.payload->indices.begin(),span.payload->indices.begin()+span.indexCount);
        }
        const auto remaining=range->second-needed;const auto after=range->first+needed;
        // Publish both associative owners before removing the available range.
        entries_.push_back(std::move(value));auto entry=std::prev(entries_.end());
        try {lookup_.emplace(hash,entry);}catch(...) {entries_.erase(entry);throw;}
        if(remaining) {
            try {free_.emplace(after,remaining);}catch(...) {
                EraseLookup(entry);entries_.erase(entry);throw;
            }
        }
        free_.erase(range);Touch(entry);
        return &*entry;
    }
    void InvalidateUploads() {for(auto& entry:entries_)entry.uploaded=false;}
    void PublishUploads(const std::vector<VkResidentIndexEntry*>& entries) {
        for(auto* entry:entries)entry->uploaded=true;
    }
private:
    using Entries=std::list<VkResidentIndexEntry>;
    using Ranges=std::map<std::uint32_t,std::uint32_t>;
    Ranges::iterator Find(std::uint32_t count) {
        return std::find_if(free_.begin(),free_.end(),[&](const auto& range){return range.second>=count;});
    }
    void Touch(Entries::iterator entry) {
        if(entry->lastGather!=gather_) {active_.push_back(&*entry);entry->lastGather=gather_;}
        entries_.splice(entries_.end(),entries_,entry);
    }
    void EraseLookup(Entries::iterator entry) {
        const auto candidates=lookup_.equal_range(entry->hash);
        for(auto at=candidates.first;at!=candidates.second;++at)if(at->second==entry) {lookup_.erase(at);return;}
    }
    void Evict(Entries::iterator entry) {
        Require(entry->lastGather!=gather_,"Cannot recycle resident indices referenced by the current frame");
        auto first=entry->first;auto count=entry->allocated;
        auto next=free_.lower_bound(first);
        if(next!=free_.begin()) {
            auto previous=std::prev(next);
            if(previous->first+previous->second==first) {
                first=previous->first;count+=previous->second;free_.erase(previous);
            }
        }
        next=free_.lower_bound(first);
        if(next!=free_.end() && first+count==next->first) {count+=next->second;free_.erase(next);}
        free_.emplace(first,count);EraseLookup(entry);entries_.erase(entry);
    }
    std::uint64_t gather_{};
    std::uint32_t capacity_{};
    Entries entries_;
    Ranges free_;
    std::unordered_multimap<std::uint64_t,Entries::iterator> lookup_;
    std::vector<VkResidentIndexEntry*> active_;
};

// The same draw emitter targets either Vulkan directly or an exact compact
// value stream. Only native Vulkan call arguments are retained here; game
// objects, CPU transforms and decoded resources are not owned by this stream.
struct VkDirectDrawRecorder {
    VkCommandBuffer commands{};
    void Descriptor(VkPipelineLayout layout,std::uint32_t set,VkDescriptorSet descriptor) {
        vkCmdBindDescriptorSets(commands,VK_PIPELINE_BIND_POINT_GRAPHICS,layout,set,1,&descriptor,0,nullptr);
    }
    void Vertex(VkBuffer buffer) {const VkDeviceSize offset=0;vkCmdBindVertexBuffers(commands,0,1,&buffer,&offset);}
    void VertexExtra(VkBuffer buffer) {const VkDeviceSize offset=0;vkCmdBindVertexBuffers(commands,1,1,&buffer,&offset);}
    void Index(VkBuffer buffer) {vkCmdBindIndexBuffer(commands,buffer,0,VK_INDEX_TYPE_UINT32);}
    void Pipeline(VkPipeline pipeline) {vkCmdBindPipeline(commands,VK_PIPELINE_BIND_POINT_GRAPHICS,pipeline);}
    void Viewport(const VkViewport& value) {vkCmdSetViewport(commands,0,1,&value);}
    void Scissor(const VkRect2D& value) {vkCmdSetScissor(commands,0,1,&value);}
    void Blend(float value) {const float values[]={value,value,value,value};vkCmdSetBlendConstants(commands,values);}
    void Push(VkPipelineLayout layout,const VkNativeDrawPush& value) {
        vkCmdPushConstants(commands,layout,VK_SHADER_STAGE_FRAGMENT_BIT|VK_SHADER_STAGE_VERTEX_BIT,0,sizeof(value),&value);
    }
    void PushTrack(VkPipelineLayout layout,const VkTrackDrawPush& value) {vkCmdPushConstants(commands,layout,VK_SHADER_STAGE_VERTEX_BIT|VK_SHADER_STAGE_FRAGMENT_BIT,0,sizeof(value),&value);}
    void Indirect(VkBuffer buffer,VkDeviceSize offset,std::uint32_t count) {
        vkCmdDrawIndexedIndirect(commands,buffer,offset,count,sizeof(VkDrawIndexedIndirectCommand));
    }
    void Indexed(std::uint32_t count,std::uint32_t first,std::uint32_t instance) {
        vkCmdDrawIndexed(commands,count,1,first,0,instance);
    }
    void Draw(std::uint32_t count,std::uint32_t instances,std::uint32_t first) {
        vkCmdDraw(commands,count,instances,first,0);
    }
    void SourceViewportClear(const VkRect2D& rectangle,float clearDepth) {
        // Original PC begin_world_viewport clears0x003A4D3A and depth1.
        VkClearAttachment attachments[2]{};
        attachments[0].aspectMask=VK_IMAGE_ASPECT_COLOR_BIT;
        attachments[0].clearValue.color={{58.0f/255.0f,77.0f/255.0f,58.0f/255.0f,0.0f}};
        attachments[1].aspectMask=VK_IMAGE_ASPECT_DEPTH_BIT;
        attachments[1].clearValue.depthStencil.depth=clearDepth;
        const VkClearRect region{rectangle,0,1};
        vkCmdClearAttachments(commands,2,attachments,1,&region);
    }
};
struct VkDrawProgram {
    enum class Call:std::uint64_t {Descriptor,Vertex,Index,Pipeline,Viewport,Scissor,Blend,Push,Indirect,Indexed,Draw,VertexExtra,TrackPush,SourceViewportClear};
    std::vector<std::uint64_t> words;
    bool overflow{};
    static constexpr std::size_t MaximumWords=32768;
    template<class T>void Value(const T& value) {
        static_assert(std::is_trivially_copyable_v<T>,"Native command key must own exact value bytes");
        if(overflow)return;
        const auto at=words.size();
        if(at+(sizeof(T)+7)/8>MaximumWords) {overflow=true;return;}
        words.resize(at+(sizeof(T)+7)/8);
        std::memcpy(words.data()+at,&value,sizeof(T));
    }
    template<class... T>void Add(Call call,const T&... values) {Value(call);(Value(values),...);}
    void Descriptor(VkPipelineLayout layout,std::uint32_t set,VkDescriptorSet descriptor) {Add(Call::Descriptor,layout,set,descriptor);}
    void Vertex(VkBuffer buffer) {Add(Call::Vertex,buffer);}
    void VertexExtra(VkBuffer buffer) {Add(Call::VertexExtra,buffer);}
    void Index(VkBuffer buffer) {Add(Call::Index,buffer);}
    void Pipeline(VkPipeline pipeline) {Add(Call::Pipeline,pipeline);}
    void Viewport(const VkViewport& value) {Add(Call::Viewport,value);}
    void Scissor(const VkRect2D& value) {Add(Call::Scissor,value);}
    void Blend(float value) {Add(Call::Blend,value);}
    void Push(VkPipelineLayout layout,const VkNativeDrawPush& value) {Add(Call::Push,layout,value);}
    void PushTrack(VkPipelineLayout layout,const VkTrackDrawPush& value) {Add(Call::TrackPush,layout,value);}
    void Indirect(VkBuffer buffer,VkDeviceSize offset,std::uint32_t count) {Add(Call::Indirect,buffer,offset,count);}
    void Indexed(std::uint32_t count,std::uint32_t first,std::uint32_t instance) {Add(Call::Indexed,count,first,instance);}
    void Draw(std::uint32_t count,std::uint32_t instances,std::uint32_t first) {Add(Call::Draw,count,instances,first);}
    void SourceViewportClear(const VkRect2D& rectangle,float clearDepth) {Add(Call::SourceViewportClear,rectangle,clearDepth);}
    template<class T>T Read(std::size_t& at) const {
        constexpr auto size=(sizeof(T)+7)/8;
        Require(at<=words.size() && size<=words.size()-at,"Native recorded draw argument is truncated");
        T value;std::memcpy(&value,words.data()+at,sizeof(T));at+=size;return value;
    }
    void Replay(VkCommandBuffer commands) const {
        VkDirectDrawRecorder writer{commands};
        std::size_t at=0;
        while(at<words.size())switch(Read<Call>(at)) {
        case Call::Descriptor: {
            const auto layout=Read<VkPipelineLayout>(at);const auto set=Read<std::uint32_t>(at);
            writer.Descriptor(layout,set,Read<VkDescriptorSet>(at));break;
        }
        case Call::Vertex:writer.Vertex(Read<VkBuffer>(at));break;
        case Call::VertexExtra:writer.VertexExtra(Read<VkBuffer>(at));break;
        case Call::TrackPush: {const auto layout=Read<VkPipelineLayout>(at);writer.PushTrack(layout,Read<VkTrackDrawPush>(at));break;}
        case Call::Index:writer.Index(Read<VkBuffer>(at));break;
        case Call::Pipeline:writer.Pipeline(Read<VkPipeline>(at));break;
        case Call::Viewport:writer.Viewport(Read<VkViewport>(at));break;
        case Call::Scissor:writer.Scissor(Read<VkRect2D>(at));break;
        case Call::SourceViewportClear: {const auto rectangle=Read<VkRect2D>(at);writer.SourceViewportClear(rectangle,Read<float>(at));break;}
        case Call::Blend:writer.Blend(Read<float>(at));break;
        case Call::Push: {
            const auto layout=Read<VkPipelineLayout>(at);writer.Push(layout,Read<VkNativeDrawPush>(at));break;
        }
        case Call::Indirect: {
            const auto buffer=Read<VkBuffer>(at);const auto offset=Read<VkDeviceSize>(at);
            writer.Indirect(buffer,offset,Read<std::uint32_t>(at));break;
        }
        case Call::Indexed: {
            const auto count=Read<std::uint32_t>(at),first=Read<std::uint32_t>(at),instance=Read<std::uint32_t>(at);
            writer.Indexed(count,first,instance);break;
        }
        case Call::Draw: {
            const auto count=Read<std::uint32_t>(at),instances=Read<std::uint32_t>(at),first=Read<std::uint32_t>(at);
            writer.Draw(count,instances,first);break;
        }
        default:throw std::runtime_error("Native recorded draw operation is invalid");
        }
    }
};

// Compare complete draw prefixes. On the first mismatch replay that short
// prefix, then forward the rest directly. A changing scene is traversed once;
// it never builds and replays the entire missed secondary in two passes.
struct VkCaptureDrawRecorder {
    VkDirectDrawRecorder direct;
    VkDrawProgram& key;
    const VkDrawProgram* previous{};
    const VkCommandBufferInheritanceInfo& inheritance;
    std::size_t compared{};
    bool recording{};
    void Begin() {
        vkRequired(vkResetCommandBuffer(direct.commands,0),"vkResetCommandBuffer(recording)");
        VkCommandBufferBeginInfo begin{};begin.sType=VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
        begin.flags=VK_COMMAND_BUFFER_USAGE_RENDER_PASS_CONTINUE_BIT;begin.pInheritanceInfo=&inheritance;
        vkRequired(vkBeginCommandBuffer(direct.commands,&begin),"vkBeginCommandBuffer(recording)");
        recording=true;
    }
    bool EqualTail() const noexcept {
        return previous && key.words.size()<=previous->words.size() && compared<=key.words.size() &&
            std::memcmp(key.words.data()+compared,previous->words.data()+compared,
                (key.words.size()-compared)*sizeof(key.words[0]))==0;
    }
    template<class Append,class Emit>void Operation(Append append,Emit emit,bool draw=false) {
        const auto before=key.words.size();append();
        if(recording) {emit();return;}
        if(key.overflow) {
            key.words.resize(before);Begin();key.Replay(direct.commands);emit();
        } else if(draw) {
            if(!EqualTail()) {Begin();key.Replay(direct.commands);}
            compared=key.words.size();
        }
    }
    bool Finish() {
        if(!recording && !key.overflow && previous && key.words.size()==previous->words.size() && EqualTail())return true;
        if(!recording) {Begin();key.Replay(direct.commands);}
        vkRequired(vkEndCommandBuffer(direct.commands),"vkEndCommandBuffer(recording)");return false;
    }
    void Descriptor(VkPipelineLayout layout,std::uint32_t set,VkDescriptorSet descriptor)
    {Operation([&]{key.Descriptor(layout,set,descriptor);},[&]{direct.Descriptor(layout,set,descriptor);});}
    void Vertex(VkBuffer buffer) {Operation([&]{key.Vertex(buffer);},[&]{direct.Vertex(buffer);});}
    void VertexExtra(VkBuffer buffer) {Operation([&]{key.VertexExtra(buffer);},[&]{direct.VertexExtra(buffer);});}
    void Index(VkBuffer buffer) {Operation([&]{key.Index(buffer);},[&]{direct.Index(buffer);});}
    void Pipeline(VkPipeline pipeline) {Operation([&]{key.Pipeline(pipeline);},[&]{direct.Pipeline(pipeline);});}
    void Viewport(const VkViewport& value) {Operation([&]{key.Viewport(value);},[&]{direct.Viewport(value);});}
    void Scissor(const VkRect2D& value) {Operation([&]{key.Scissor(value);},[&]{direct.Scissor(value);});}
    void Blend(float value) {Operation([&]{key.Blend(value);},[&]{direct.Blend(value);});}
    void SourceViewportClear(const VkRect2D& rectangle,float clearDepth) {Operation([&]{key.SourceViewportClear(rectangle,clearDepth);},[&]{direct.SourceViewportClear(rectangle,clearDepth);},true);}
    void Push(VkPipelineLayout layout,const VkNativeDrawPush& value)
    {Operation([&]{key.Push(layout,value);},[&]{direct.Push(layout,value);});}
    void PushTrack(VkPipelineLayout layout,const VkTrackDrawPush& value)
    {Operation([&]{key.PushTrack(layout,value);},[&]{direct.PushTrack(layout,value);});}
    void Indirect(VkBuffer buffer,VkDeviceSize offset,std::uint32_t count)
    {Operation([&]{key.Indirect(buffer,offset,count);},[&]{direct.Indirect(buffer,offset,count);},true);}
    void Indexed(std::uint32_t count,std::uint32_t first,std::uint32_t instance)
    {Operation([&]{key.Indexed(count,first,instance);},[&]{direct.Indexed(count,first,instance);},true);}
    void Draw(std::uint32_t count,std::uint32_t instances,std::uint32_t first)
    {Operation([&]{key.Draw(count,instances,first);},[&]{direct.Draw(count,instances,first);},true);}
};

struct VkNativeBuffer {VkBuffer buffer{};VkDeviceMemory memory{};VkDeviceSize size{};void* mapped{};VkDeviceAddress address{};std::uint32_t memoryType{UINT32_MAX};};
struct VkNativeImage {VkImage image{};VkDeviceMemory memory{};VkImageView view{};};
struct VkNativeTextureKey {
    const TextureInfo* source{};
    bool repeatedPadding{true};
    bool operator==(const VkNativeTextureKey& other) const noexcept
    {return source==other.source && repeatedPadding==other.repeatedPadding;}
    bool operator<(const VkNativeTextureKey& other) const noexcept
    {return source!=other.source ? std::less<const TextureInfo*>{}(source,other.source):repeatedPadding<other.repeatedPadding;}
};
struct VkNativeTextureKeyHash {
    std::size_t operator()(const VkNativeTextureKey& key) const noexcept
    {return std::hash<const TextureInfo*>{}(key.source)^(key.repeatedPadding ? std::size_t(0x9e3779b9u):0u);}
};
inline bool NativeUntexturedPcGouraud(const EcstasyDrawCommand& draw) noexcept
{
    return draw.kind==EcstasyDrawKind::SolidStrip && draw.strip && draw.strip->pcTrack &&
        draw.strip->pcTrack->technique==5 && !draw.strip->pcTrack->textureEnabled;
}
inline bool NativeDrawClampsTexture(const EcstasyDrawCommand& draw) noexcept
{
    return !draw.sampledTarget && draw.kind!=EcstasyDrawKind::ScreenFilterPolygon &&
        draw.kind!=EcstasyDrawKind::RenderTargetStrip && draw.kind!=EcstasyDrawKind::DestinationFilterPass &&
        (draw.nativeRenderEggState&EcstasyRenderEggClampTopLeft)!=0;
}
inline VkNativeTextureKey NativeTextureKey(const TextureInfo& texture,bool forcedClamp)
{
    const auto* descriptor=texture.descriptor;
    Require(descriptor && descriptor->authoredRecord && descriptor->authoredRecordSize>=164,
        "Native texture context lost its retained descriptor");
    const auto* wire=descriptor->authoredRecord;
    Require(wire[0x48]<=14 && wire[0x49]<=14,"Native texture context has invalid dimensions");
    const bool repeatNpot=((wire[0x4c]&1u) && ReadU16(wire+0x24)<(1u<<wire[0x48])) ||
        ((wire[0x4c]&2u) && ReadU16(wire+0x26)<(1u<<wire[0x49]));
    // The same retained texture can be drawn in both source contexts. A
    // forced region-clamp uses the previous padded image byte-for-byte;
    // only a repeating NPOT context gets the repaired native extension.
    return {&texture,!(forcedClamp && repeatNpot)};
}
inline void CollectNativeTextureReferences(std::vector<VkNativeTextureKey>& referenced,
    const std::vector<EcstasyDrawCommand>& commands)
{
    struct SeenTexture {
        const TextureInfo* source{};
        unsigned contexts{};
    };
    std::array<SeenTexture,1024> seen{};
    referenced.clear();
    for(const auto& draw:commands) {
        if(draw.kind==EcstasyDrawKind::FogPass || draw.kind==EcstasyDrawKind::FocusMaskPass ||
            draw.kind==EcstasyDrawKind::DepthOfFieldPass || draw.kind==EcstasyDrawKind::BlackAndWhitePass ||
            draw.kind==EcstasyDrawKind::SourceViewportClear)continue;
        if(draw.sampledTarget) {
            Require(!draw.texture,"Target-sampled draw has conflicting image owners");continue;
        }
        if(draw.strip && draw.strip->pcTrack)for(const auto* stage:draw.strip->pcTrack->textures)if(stage) {
            auto* texture=textureInfoForDescriptor(stage);Require(texture,"PC-track texture has no loaded canonical owner");
            referenced.push_back(NativeTextureKey(*texture,false));
        }
        if(NativeUntexturedPcGouraud(draw)) {Require(!draw.texture,"Source NamedGouraud has a conflicting texture owner");continue;}
        Require(draw.texture,"Vulkan draw lost its actual texture");
        const bool clamp=NativeDrawClampsTexture(draw);
        const auto address=reinterpret_cast<std::uintptr_t>(draw.texture);
        auto& entry=seen[((address>>4)^(address>>12)^(address>>20))&(seen.size()-1)];
        const unsigned context=1u<<static_cast<unsigned>(clamp);
        if(entry.source!=draw.texture)entry={draw.texture,0};
        if(entry.contexts&context)continue;
        referenced.push_back(NativeTextureKey(*draw.texture,clamp));
        entry.contexts|=context;
    }
    // Sorting still coalesces cache collisions and identical clamp/repeat images.
    std::sort(referenced.begin(),referenced.end());
    referenced.erase(std::unique(referenced.begin(),referenced.end()),referenced.end());
}
// CPU scratch for one sealed frame only. Collection stays at its original
// first-use point, preserving preflight short-circuit/error/fence ordering.
// The view owns no resource and never survives this Render invocation.
class VkNativeFrameTextureReferences {
public:
    VkNativeFrameTextureReferences(const std::vector<EcstasyDrawCommand>& commands,
        std::vector<VkNativeTextureKey>& scratch) noexcept
        :commands_(commands),keys_(scratch) {}
    const std::vector<VkNativeTextureKey>& Get() const {
        if(!collected_) {
            CollectNativeTextureReferences(keys_,commands_);
            collected_=true;
        }
        return keys_;
    }
private:
    const std::vector<EcstasyDrawCommand>& commands_;
    std::vector<VkNativeTextureKey>& keys_;
    mutable bool collected_{};
};

inline bool NativeTextureReferenced(const std::vector<VkNativeTextureKey>& referenced,VkNativeTextureKey key)
{return std::binary_search(referenced.begin(),referenced.end(),key);}

struct VkDrawTexture {
    VkNativeImage image;VkSampler sampler{},magnifiedSampler{},uiSampler{};VkDescriptorSet descriptor{};
    std::uint32_t width{},height{},levels{};
    // Identity is only an associative token. It is never dereferenced after
    // its source frame. Reuse requires exact descriptors and either the
    // same published immutable byte range or a fresh byte comparison.
    // Escaped writable pointers and borrowed movie planes always use the
    // latter path. No game resource owner is retained here.
    const TextureInfo* source{};
    bool repeatedPadding{true};
    bool backendNeutral{};
    std::array<std::uint8_t,164> sourceDescriptor{};
    std::vector<std::uint8_t> sourcePixels,sourcePalette;
    std::int32_t sourcePaletteBytes{};
    // Weak lifetime witnesses keep no track/menu resource alive. A texture
    // absent from one alternating environment face is still reusable while
    // its actual pack metadata and loaded bytes remain owned by the game.
    std::weak_ptr<const TextureMetadataStorage> metadataOwner;
    std::weak_ptr<TexturePixelStorage> pixelOwner,paletteOwner;
    std::size_t sourcePixelOffset{},sourcePaletteOffset{};
    bool hasPaletteOwner{},sourcePaletteLinear{};
    std::uint64_t lastReferencedFrame{};
    std::uint64_t validatedGather{};
    bool uploadCompleted{};
    bool OwnersAlive() const noexcept
    {
        return backendNeutral || (!metadataOwner.expired() && !pixelOwner.expired() &&
            (!hasPaletteOwner || !paletteOwner.expired()));
    }
    void CaptureOwners(const TextureInfo& texture)
    {
        metadataOwner=textureMetadataOwner(texture.descriptor);
        pixelOwner=texture.pixels.borrowed ? std::weak_ptr<TexturePixelStorage>{}:texture.pixels.owner;
        paletteOwner=texture.palette.borrowed ? std::weak_ptr<TexturePixelStorage>{}:texture.palette.owner;
        sourcePixelOffset=texture.pixels.offset;sourcePaletteOffset=texture.palette.offset;
        sourcePaletteLinear=texture.palette.nativeLinearPalette;
        hasPaletteOwner=!sourcePalette.empty();
    }
    bool Matches(const TextureInfo& texture) const noexcept
    {
        const auto* textureDescriptor=texture.descriptor;
        if(!uploadCompleted || !image.image || !textureDescriptor || !textureDescriptor->authoredRecord ||
            textureDescriptor->authoredRecordSize<sourceDescriptor.size() ||
            std::memcmp(textureDescriptor->authoredRecord,sourceDescriptor.data(),sourceDescriptor.size()) ||
            !texture.pixels.Data() || texture.pixels.size<sourcePixels.size() ||
            texture.paletteBytes!=sourcePaletteBytes || texture.palette.nativeLinearPalette!=sourcePaletteLinear ||
            (!sourcePalette.empty() && (!texture.palette.Data() || texture.palette.size<sourcePalette.size())))return false;
        const auto sameBytes=[&](const TextureByteView& view,
            const std::weak_ptr<TexturePixelStorage>& owner,std::size_t offset,
            const std::vector<std::uint8_t>& bytes) {
            if(!view.borrowed && view.owner && view.offset==offset &&
                view.owner->PublishedReadOnly() && owner.lock()==view.owner) {
                return true;
            }

            return std::memcmp(view.Data(),bytes.data(),bytes.size())==0;
        };
        return sameBytes(texture.pixels,pixelOwner,sourcePixelOffset,sourcePixels) &&
            (sourcePalette.empty() || sameBytes(texture.palette,paletteOwner,sourcePaletteOffset,sourcePalette));
    }
};
struct VkDecodedTexture {
    VkNativeTextureKey key{};
    std::uint32_t width{},height{};
    std::size_t sourceBytes{};
    std::vector<std::uint8_t> pixels;
    std::vector<VkBufferImageCopy> copies;
    std::exception_ptr failure;
    bool prepareImage{};
    VkNativeImage preparedImage;
};
struct VkDrawTarget {
    VkNativeImage color,depth,previous;
    VkImageView reflectionSampleView{},previousReflectionSampleView{};
    // Current-stage snapshot, never aliases previous-frame history.
    VkNativeImage feedback;
    VkDescriptorPool feedbackPool{};
    VkDescriptorSet feedbackDescriptor{},filterFeedbackDescriptor{};
    bool feedbackInitialized{};
    VkFramebuffer framebuffer{};
    VkSampler sampler{},magnifiedSampler{};
    VkDescriptorPool descriptorPool{};
    VkDescriptorSet descriptor{},previousDescriptor{};
    std::uint32_t width{},height{};
    bool initialized{};
};

struct VkDrawBatch {
    static constexpr std::uint32_t NoTexturePage=UINT32_MAX;
    static constexpr std::uint32_t ParticleRecordSize=6;
    std::uint32_t first{},count{};
    const EditorMarkerSolidGeometry::PcTrackStrip* pcTrack{};
    std::array<std::size_t,4> trackTextures{};
    VkDescriptorSet trackDescriptor{};
    std::array<float,4> trackFog{};
    std::array<float,2> trackScroll{};
    bool indexed{};
    bool particleQuads{};
    bool residentGeometry{};
    bool residentIndices{};
    bool viewMaskedResidentIndices{};
    std::uint32_t nativeSpanFirst{},nativeSpanCount{};
    float nativeLodBias{};
    std::size_t texture{};
    std::uint32_t texturePage{NoTexturePage};
    std::int32_t target{},sampledTarget{-1};
    std::uint32_t feedbackGroup{};
    bool sampledPreviousFrame{};
    std::uint32_t blend{};
    float blendConstant{};
    bool depth{};
    bool depthWrite{};
    bool sourceDepthDirect{};
    bool postProcess{};
    bool sourceViewportClear{};
    bool showcaseEnvironmentBlend{};
    bool pcGlassMask{};
    bool screenLinearColor{};
    bool wireframe{},untextured{},clampTopLeft{};
    VkRect2D scissor{};
    VkViewport viewport{};
    std::int32_t textureFunction{},alphaTest{};
    float lodScale{1.0f};
    std::int32_t minification{};
    std::uint32_t focusFirst{};
    std::int32_t focusPassCount{};
    float focusBlend{};
    // This model-owned transform is no longer redundantly applied to every
    // source vertex on the CPU. GPU push constants affect draw continuity:
    // different instances must never merge even with identical materials.
    std::uint8_t nativeGpuPosition{}; // Nonzero: GPU transform; bit 3: packed draw mip byte.
    bool gpuGenerated{};
    std::uint16_t generatedRaster{UINT16_MAX};
    std::uint32_t nativeIndirectCount{},nativeTransformIndex{},nativeShadingIndex{};
    float nativeTextureQScale{};
    // Borrow the immutable source-frame snapshot through Gather/record/submit.
    // GPU records and push constants receive values before frame->Complete().
    // Prepared presentation never reads this transient CPU batch field.
    const std::array<float,16>* nativeLocalToClip{};
    std::array<float,4> nativeClipMapping{{1.0f,1.0f,0.0f,0.0f}};
    bool SameSourceTrackState(const VkDrawBatch& previous) const noexcept
    {
        if(!pcTrack || !previous.pcTrack)return pcTrack==previous.pcTrack;
        if(trackTextures!=previous.trackTextures || trackFog!=previous.trackFog ||
            trackScroll!=previous.trackScroll || nativeClipMapping!=previous.nativeClipMapping ||
            !(nativeLocalToClip==previous.nativeLocalToClip ||
              (nativeLocalToClip && previous.nativeLocalToClip && *nativeLocalToClip==*previous.nativeLocalToClip)))return false;
        if(pcTrack==previous.pcTrack)return true;
        for(std::size_t stage=0;stage<4;++stage) {
            const auto& a=pcTrack->samplers[stage];const auto& b=previous.pcTrack->samplers[stage];
            if(a.addressU!=b.addressU || a.addressV!=b.addressV || a.minFilter!=b.minFilter ||
                a.magFilter!=b.magFilter || a.mipFilter!=b.mipFilter || a.lodBias!=b.lodBias ||
                a.anisotropy!=b.anisotropy || a.border!=b.border)return false;
        }
        return true;
    }
    bool SameDrawState(const VkDrawBatch& previous,bool indexedTextures=false) const noexcept
    {
        return sourceViewportClear==previous.sourceViewportClear && SameSourceTrackState(previous) && residentGeometry==previous.residentGeometry && residentIndices==previous.residentIndices &&
            viewMaskedResidentIndices==previous.viewMaskedResidentIndices &&
            nativeGpuPosition==previous.nativeGpuPosition &&
            indexed==previous.indexed && particleQuads==previous.particleQuads &&
            (indexedTextures || texture==previous.texture) &&
            target==previous.target && sampledTarget==previous.sampledTarget &&
            feedbackGroup==previous.feedbackGroup &&
            sampledPreviousFrame==previous.sampledPreviousFrame && blend==previous.blend &&
            blendConstant==previous.blendConstant && depth==previous.depth && depthWrite==previous.depthWrite && sourceDepthDirect==previous.sourceDepthDirect &&
            postProcess==previous.postProcess && showcaseEnvironmentBlend==previous.showcaseEnvironmentBlend && pcGlassMask==previous.pcGlassMask &&
            screenLinearColor==previous.screenLinearColor &&
            wireframe==previous.wireframe &&
            untextured==previous.untextured && clampTopLeft==previous.clampTopLeft &&
            textureFunction==previous.textureFunction && alphaTest==previous.alphaTest &&
            focusFirst==previous.focusFirst && focusPassCount==previous.focusPassCount && focusBlend==previous.focusBlend &&
            lodScale==previous.lodScale && minification==previous.minification &&
            scissor.offset.x==previous.scissor.offset.x && scissor.offset.y==previous.scissor.offset.y &&
            scissor.extent.width==previous.scissor.extent.width && scissor.extent.height==previous.scissor.extent.height &&
            viewport.x==previous.viewport.x && viewport.y==previous.viewport.y &&
            viewport.width==previous.viewport.width && viewport.height==previous.viewport.height &&
            viewport.minDepth==previous.viewport.minDepth && viewport.maxDepth==previous.viewport.maxDepth;
    }
    bool Continues(const VkDrawBatch& previous) const noexcept
    {
        const auto previousEnd=previous.first+static_cast<std::uint64_t>(previous.count)*
            (particleQuads ? ParticleRecordSize:1u);
        return !sourceViewportClear && !previous.sourceViewportClear && SameDrawState(previous) && previousEnd==first &&
            (!residentGeometry || previous.nativeSpanFirst+previous.nativeSpanCount==nativeSpanFirst) &&
            (!nativeGpuPosition || ((nativeLocalToClip==previous.nativeLocalToClip ||
                (nativeLocalToClip && previous.nativeLocalToClip && *nativeLocalToClip==*previous.nativeLocalToClip)) &&
                nativeClipMapping==previous.nativeClipMapping && nativeTextureQScale==previous.nativeTextureQScale &&
                nativeShadingIndex==previous.nativeShadingIndex && nativeLodBias==previous.nativeLodBias));
    }
};

// Explicit native Windows/Vulkan adapter: repair prepared image slots after
// fence-gated residency compaction. Shared by the renderer and its bounded
// deterministic contract witness; no game state or additional ELF credit.
void RemapPreparedTextureIndices(std::vector<VkDrawBatch>& batches,
    const std::vector<VkNativeTextureKey>& previousKeys,const std::vector<VkDrawTexture>& current,
    const std::unordered_map<VkNativeTextureKey,std::size_t,VkNativeTextureKeyHash>& currentIndices);

struct VkFogDepthPlan {
    std::size_t first{},last{};
    bool present{},direct{};
};

inline VkFogDepthPlan PlanFogDepth(const std::vector<VkDrawBatch*>& packets)
{
    VkFogDepthPlan plan;
    for(std::size_t index=0;index<packets.size();++index) {
        const auto function=packets[index]->textureFunction;
        if(function!=5 && function!=6)continue;
        if(!plan.present)plan.first=index;
        plan.last=index;plan.present=true;
    }
    if(!plan.present)return plan;
    plan.direct=true;
    // All source views share the resolved main Z image. A later view must
    // still read the FIRST fog stage's snapshot if an authored packet uses
    // depth between readers. That stream needs the original separate copy.
    // Otherwise omit the depth attachment entirely while sampling it: even
    // a depth-disabled attachment STORE/resolve may write the same image.
    for(auto index=plan.first;index<=plan.last;++index) {
        const auto& packet=*packets[index];
        if(packet.depth || packet.depthWrite) {plan.direct=false;break;}
    }
    return plan;
}

inline void ResolveNativeResidentIndices(VkResidentGeometryCache& geometry,VkResidentIndexCache& merged,
    const std::vector<const VkResidentGeometryEntry*>& spans,std::vector<std::uint32_t>& indices,
    std::vector<VkDrawBatch>& batches,std::vector<std::uint32_t>& fixedSlots,std::uint64_t gather)
{
    fixedSlots.clear();
    for(auto& batch:batches) {
        // PCO1 views retain immutable resident vertices, while their exact
        // selected triangle indices already occupy the frame index stream.
        if(!batch.residentGeometry || batch.viewMaskedResidentIndices)continue;
        if(batch.nativeSpanCount==1) {
            // An isolated strip uses its mesh slot directly. Nearby draws
            // can enter and leave the visible set without rebuilding it.
            auto& entry=geometry.Entry(spans[batch.nativeSpanFirst]->slot);
            Require(entry.indexCount==batch.count,"Resident strip index extent changed during Gather");
            batch.first=entry.slot*VkResidentGeometryCache::IndicesPerSlot;
            batch.residentIndices=true;
            if(entry.fixedIndexGather!=gather) {
                fixedSlots.push_back(entry.slot);
                entry.fixedIndexGather=gather;
            }
        } else if(auto* entry=merged.Acquire(spans,batch.nativeSpanFirst,batch.nativeSpanCount)) {
            Require(entry->shadow.size()==batch.count,"Resident merged index extent changed during Gather");
            batch.residentIndices=true;batch.first=geometry.FixedIndexCount()+entry->first;
        } else {
            // Capacity pressure changes only transport; preserve one indexed
            // draw and the exact same triangle order in the frame buffer.
            Require(indices.size()+batch.count<=std::numeric_limits<std::uint32_t>::max(),
                "Native streamed frame index count exceeds32-bit draw range");
            batch.first=static_cast<std::uint32_t>(indices.size());
            for(std::size_t at=batch.nativeSpanFirst;at<static_cast<std::size_t>(batch.nativeSpanFirst)+batch.nativeSpanCount;++at) {
                const auto& source=*spans[at];
                indices.insert(indices.end(),source.payload->indices.begin(),source.payload->indices.begin()+source.indexCount);
            }
        }
    }
}


inline std::array<float,4> vulkanColor(std::uint32_t color,float alphaScale)
{
    return {static_cast<float>(color&255u)/128.0f,static_cast<float>((color>>8)&255u)/128.0f,
        static_cast<float>((color>>16)&255u)/128.0f,static_cast<float>(color>>24)*alphaScale/128.0f};
}
} // namespace ecstasy_detail

using namespace ecstasy_detail;

struct EcstasyVulkanDevice::Storage {
    EcstasyVulkanOptions options;
    std::uint64_t completedFrameSerial{};
    float actualAnisotropy{1.0f};
    VkInstance instance{};
    VkPhysicalDevice physical{};
    VkPhysicalDeviceProperties properties{};
    VkPhysicalDeviceMemoryProperties memoryProperties{};
    VkDevice device{};
    VkQueue queue{};
    std::unique_ptr<VkNativeQueueDispatch> queueDispatch;
    VkNativeQueueDispatch::Result queueStatistics;
    std::uint64_t sceneSubmission{},handledRecreate{};
    bool queueNeedsRecreation{};
    bool presentFenceSync{};
    bool surfaceModeCapabilities{};
    std::uint32_t queueFamily{},timestampValidBits{};
    VkQueryPool timestampQueries{};
    std::uint64_t nextSubmission{},querySubmission{};
    EcstasyVulkanFrameStatistics statistics;
    VkSurfaceKHR surface{};
    VkSwapchainKHR swapchain{};
    VkFormat swapFormat{};
    VkPresentModeKHR nativePresentMode{VK_PRESENT_MODE_FIFO_KHR};
    std::vector<VkImage> swapImages;
    std::uint64_t presentationGeneration{};
    VkCommandPool commandPool{};
    VkCommandBuffer commands{};
    struct NativeRecordingSlot {
        VkCommandBuffer buffer{};
        VkDrawProgram retained,scratch;
        VkRenderPass pass{};VkFramebuffer framebuffer{};
        std::uint64_t generation{};
        bool valid{};
    };
    struct NativeRecordingLane {
        VkCommandPool pool{};
        std::vector<NativeRecordingSlot> buffers;
        std::size_t used{};
    };
    // One externally synchronized command pool per simultaneous recording
    // job. A lane can be reused by a later job only after the prior batch
    // drains; its buffers remain intact until this frame's GPU fence.
    std::vector<NativeRecordingLane> recordingLanes;
    std::atomic<std::uint64_t> recordingGeneration{1};
    VkFence fence{};
    VkRenderPass renderPass{},auxiliaryRenderPass{},preserveRenderPass{},postProcessRenderPass{},resumeRenderPass{};
    VkRenderPass focusBlurRenderPass{};
    VkRenderPass multisampleRenderPass{},resumeMultisampleRenderPass{};
    VkRenderPass depthSamplingRenderPass{};
    VkSampleCountFlagBits samples{VK_SAMPLE_COUNT_1_BIT};
    VkExtent2D presentationExtent{};
    VkFramebuffer framebuffer{},postProcessFramebuffer{};
    VkFramebuffer depthSamplingFramebuffer{};
    VkNativeImage color,depth;
    VkNativeImage multisampleColor,multisampleDepth;
    struct SmaaResources {
        std::array<VkNativeImage,2> targets,tables;
        std::array<VkFramebuffer,2> framebuffers{};
        std::array<VkPipeline,3> pipelines{};
        std::array<VkPipelineLayout,3> layouts{};
        std::array<VkDescriptorSet,5> descriptors{};
        VkDescriptorSetLayout descriptorLayout{};
        VkDescriptorPool pool{};
        VkSampler sampler{};
        VkRenderPass renderPass{};
        VkNativeBuffer lookupUpload;
        bool tablesReady{};
    } smaa;

    // Targets7..14 are the original rear/face/remap images. Target0 owns
    // only the actual preceding presentation image; IDs0..6 alias the same
    // main color attachment. Histories prevent illegal attachment feedback.
    std::map<std::int32_t,VkDrawTarget> renderedTargets;
    VkDrawTarget fogDepth,focusSource,focusBlur;
    // This set borrows depth.view; fogDepth owns only its sampler/pool and
    // the optional COPY image. Never alias the source image's ownership.
    VkDescriptorSet fogSourceDescriptor{};
    VkNativeBuffer vertices,indices,glyphBounds,indirectCommands;
    VkNativeBuffer frameDataStaging,indirectStaging;
    bool stagedDrawData{};
    bool deltaDrawUploads{};
    NativePcieLink pcieLink;
    NativeDrawUploadCache frameUploadCache,indirectUploadCache,generatedUploadCache;
    VkMemoryPropertyFlags drawDataMemoryFlags{};
    bool nativeMultiDraw{};
    bool nativeGeneratedCommands{};
    VkPhysicalDeviceDeviceGeneratedCommandsPropertiesEXT generatedProperties{};
    PFN_vkGetBufferDeviceAddress getBufferAddress{};
    PFN_vkCreateIndirectCommandsLayoutEXT createGeneratedLayout{};
    PFN_vkDestroyIndirectCommandsLayoutEXT destroyGeneratedLayout{};
    PFN_vkCreateIndirectExecutionSetEXT createGeneratedSet{};
    PFN_vkDestroyIndirectExecutionSetEXT destroyGeneratedSet{};
    PFN_vkUpdateIndirectExecutionSetPipelineEXT updateGeneratedSet{};
    PFN_vkGetGeneratedCommandsMemoryRequirementsEXT generatedMemoryRequirements{};
    PFN_vkCmdExecuteGeneratedCommandsEXT executeGeneratedCommands{};
    PFN_vkCmdPreprocessGeneratedCommandsEXT preprocessGeneratedCommands{};
    VkIndirectCommandsLayoutEXT generatedLayout{};
    VkIndirectExecutionSetEXT generatedSet{};
    VkPipeline generatedInitialPipeline{};
    std::unordered_map<VkPipeline,std::uint32_t> generatedPipelineIndices;
    std::size_t generatedPipelinesPublished{};
    VkNativeBuffer generatedStream,generatedStaging,generatedScratch;
    struct GeneratedSequence {
        std::uint32_t pipeline{};
        float lodScale{};
        VkDrawIndirectCountIndirectCommandEXT draw{};
    };
    static_assert(sizeof(GeneratedSequence)==24 && offsetof(GeneratedSequence,draw)==8,"Native GPU command ABI");
    struct GeneratedRange {
        std::size_t first{},last{},offset{};
        std::uint32_t count{},maxDraws{};
        VkDeviceSize scratchOffset{},scratchSize{};
    };
    std::vector<GeneratedSequence> generatedSequences;
    std::array<std::vector<GeneratedRange>,15> generatedRanges;
    std::map<std::pair<std::uint32_t,std::uint32_t>,VkMemoryRequirements> generatedRequirements;
    std::map<std::array<std::uint32_t,10>,std::uint16_t> generatedRasterStates;
    std::vector<VkDrawIndexedIndirectCommand> nativeDrawCommands;
    NativeInstanceRecordCache instanceRecordCache;
    NativeInstanceRecordCache modelRecordCache;
    NativeExactRecordCache<4> compactRecordCache;
    VkNativeBuffer vertexStaging,indexStaging;
    VkNativeBuffer trackUvBuffer;
    VkNativeBuffer residentTrackUv,residentTrackUvStaging;
    std::vector<VkTrackUv> gatheredTrackUv;
    std::vector<std::uint32_t> residentTrackUvPendingUploads;
    std::vector<VkBufferCopy> residentTrackUvCopies;
    VkNativeBuffer residentVertices,residentStaging;
    VkNativeBuffer residentIndices,residentIndexStaging;
    VkResidentGeometryCache residentGeometry;
    VkResidentIndexCache residentIndexCache;
    std::vector<const VkResidentGeometryEntry*> gatheredResidentIndexSpans;
    std::vector<std::uint32_t> gatheredFixedIndexSlots,residentFixedIndexPendingUploads;
    std::vector<VkResidentIndexEntry*> residentIndexPendingUploads;
    std::vector<VkBufferCopy> residentIndexCopies;
    std::vector<std::uint32_t> residentPendingUploads;
    std::vector<VkBufferCopy> residentCopies;
    std::uint64_t residentFrameVertices{};
    std::uint64_t residentFrameIndices{};
    enum class GeometryMemory { HostCoherent, LocalCoherent, StagedDeviceLocal };
    GeometryMemory geometryMemory{GeometryMemory::HostCoherent};
    VkDescriptorSetLayout descriptorLayout{};
    VkDescriptorPool descriptorPool{};
    VkDescriptorSetLayout frameDescriptorLayout{};
    VkDescriptorPool frameDescriptorPool{};
    VkDescriptorSet frameDescriptor{};
    VkPipelineLayout pipelineLayout{},trackPipelineLayout{};
    VkDescriptorSetLayout trackDescriptorLayout{};
    VkDescriptorPool trackDescriptorPool{};
    std::uint64_t trackDescriptorGeneration{UINT64_MAX};
    std::map<std::array<std::uint64_t,8>,VkDescriptorSet> trackDescriptors;
    std::map<std::array<std::uint32_t,8>,VkSampler> trackSamplers;
    void PrepareTrackDescriptors(std::vector<VkDrawBatch>& batches);
    VkPipelineCache pipelineCache{};
    VkShaderModule vertexShader{},fragmentShader{},screenLinearFragmentShader{};
    VkShaderModule trackVertexShader{},trackFragmentShader{};
    VkShaderModule batchVertexShader{},batchFragmentShader{},particleVertexShader{};
    struct TexturePage {
        std::vector<VkDescriptorImageInfo> images,uploadedImages;
        VkDescriptorPool pool{};
        VkDescriptorSet descriptor{};
        std::uint64_t textureGeneration{};
        bool used{};
    };
    struct TextureSlot {std::uint32_t page{VkDrawBatch::NoTexturePage},first{};};
    std::vector<TexturePage> texturePages;
    std::vector<TextureSlot> batchTextureSlots;
    std::array<TextureSlot,30> batchTargetSlots{};
    VkDescriptorSetLayout batchTextureLayout{};
    std::uint32_t batchTextureCapacity{};
    std::uint64_t batchTextureGeneration{};
    using PipelineKey=std::tuple<std::uint32_t,bool,bool,bool,bool,bool,
        std::int32_t,std::int32_t,std::int32_t,bool,bool,bool,bool,bool,bool,bool,bool,std::uint32_t,std::uint16_t,bool>;
    struct PipelineState {
        PipelineKey key;
        bool multisampled{},indexedTextures{},generated{};
        std::int32_t materialMinification{};
    };
    struct PendingPipeline {
        PipelineState state;
        VkDrawBatch batch;
        bool samplingDepth{};
        VkPipeline result{};
        std::thread::id compiler;
    };
    struct PipelineFixup {VkPipeline* destination{};std::size_t pending{};};
    std::vector<PendingPipeline> pendingPipelines;
    std::map<PipelineKey,std::size_t> pendingPipelineIndices;
    std::vector<PipelineFixup> pipelineFixups;
    std::map<PipelineKey,VkPipeline> pipelines;
    PipelineKey lastPipelineKey{};
    VkPipeline lastPipeline{};
    std::vector<VkDrawTexture> textures;
    // Immutable sampler states have one device owner. Texture descriptors
    // borrow them; identical states need no per-texture driver objects.
    std::map<std::array<std::uint32_t,16>,VkSampler> textureSamplers;
    std::vector<VkDecodedTexture> decodedBeforeFence;
    std::unordered_map<VkNativeTextureKey,std::size_t,VkNativeTextureKeyHash> textureIndices;
    std::vector<VkNativeTextureKey> referencedTextures;
    std::uint64_t gatherSerial{};
    std::uint32_t journalWorkTicks{};
    bool journalWorkReported{};
    std::vector<VkVertex> gatheredVertices;
    std::vector<std::uint32_t> gatheredIndices;
    std::vector<VkDrawBatch> gatheredBatches;
    // Keep lists in the original per-target packet order, but do not scan
    // the entire draw stream again for every sampled target and effect view.
    std::array<std::vector<VkDrawBatch*>,15> targetDraws;
    std::array<std::vector<VkPipeline>,15> preparedTargetPipelines;
    void WriteDescriptors(std::uint32_t count,const VkWriteDescriptorSet* writes) {
        if(count)recordingGeneration.fetch_add(1,std::memory_order_relaxed);
        vkUpdateDescriptorSets(device,count,writes,0,nullptr);
    }
    std::array<std::vector<std::int32_t>,15> targetDependencies;
    std::array<bool,15> targetDepthCanBeDiscarded{};
    std::array<std::size_t,15> targetNativeDraws{};
    std::vector<std::array<float,4>> gatheredGlyphBounds;
    struct NativePreparedFrame {
        bool valid{};
        std::size_t sourceCommands{},textureKeys{};
        std::array<std::int32_t,3> picture{};
        std::array<double,2> displayTranslation{};
        std::array<VkDeviceSize,15> indirectOffsets{};
        EcstasyNativeHistoryReaders historyReaders;
        VkFogDepthPlan fog;
        std::set<std::int32_t> destinations;
        std::vector<EcstasyDepthTransfer> depthTransfers;
    } preparedFrame;
    // The host admits only unchanged visual generations. A repeated
    // presentation blits the final colour image, with AA and picture
    // correction already applied. No geometry, depth or history is redrawn.
    bool CanRenderPrepared() const noexcept {
        const auto& settings=nativeRenderSettings();
        return !queueNeedsRecreation && preparedFrame.valid && hasFrame && preparedFrame.picture==
            std::array<std::int32_t,3>{{settings.brightness,settings.contrast,settings.gamma}};
    }
    void InvalidatePrepared() noexcept {
        preparedFrame.valid=false;
        if(queueDispatch)queueDispatch->InvalidateImages();
        preparedFrame.depthTransfers.clear();
        preparedFrame.destinations.clear();
    }
    void CapturePreparedInputs(const EcstasyFrame& frame) {
        preparedFrame.valid=false;
        preparedFrame.sourceCommands=frame.Commands().size();
        preparedFrame.displayTranslation=frame.DisplayTranslation();
        preparedFrame.historyReaders=EcstasyFindNativeHistoryReaders(frame.Commands());
        preparedFrame.destinations.clear();
        preparedFrame.destinations.insert(0);
        std::array<bool,15> seen{};
        seen[0]=true;
        for(const auto& draw:frame.Commands()) {
            Require(draw.target && draw.target->id>=0 && draw.target->id<15,"Vulkan draw has no valid destination");
            const auto id=draw.target->id;
            if(!seen[id]) {
                seen[id]=true;
                if(id>=7)preparedFrame.destinations.insert(id);
            }
        }
        preparedFrame.depthTransfers=frame.DepthTransfers();
    }
    static constexpr VkDeviceSize textureUploadPageBytes=4u*1024u*1024u;
    struct TextureUploadPage {
        VkNativeBuffer buffer;
        VkDeviceSize used{};
        std::chrono::steady_clock::time_point lastUse{};
    };
    std::vector<TextureUploadPage> textureUploadPages;
    struct TextureCopy {
        std::size_t texture{};
        VkImage image{};VkBuffer buffer{};
        std::uint32_t first{},count{},levels{};
        bool reuse{};
    };
    std::vector<TextureCopy> textureCopies;
    std::vector<VkBufferImageCopy> textureCopyRegions;
    std::vector<VkImageMemoryBarrier> textureUploadBarriers;
    struct NativeDepthPalette {
        const EcstasyDepthPalettePass* source{};
        std::array<std::uint32_t,256> colors{};
        std::array<std::array<float,4>,256> converted{};
        std::uint64_t gathered{};
        std::uint32_t offset{};
        bool valid{};
    };
    std::array<NativeDepthPalette,8> depthPaletteCache{};
    // The sole released producer is SunResources, once per active target.
    // Retain one mapped native buffer, not one Vulkan allocation per tile
    // and frame. All reuse and growth happen after the preceding frame fence.
    static constexpr std::size_t MaximumDepthReadbacks=15;
    VkNativeBuffer depthStaging;
    struct DepthReadback {
        EcstasyDepthTransfer request;
        VkDeviceSize byteOffset{};
        std::int32_t left{},top{},width{},height{};
        float scaleX{},scaleY{};
        double translationX{},translationY{};
        double SampleX(std::int32_t index) const noexcept {
            const float source=static_cast<float>(static_cast<std::int64_t>(request.x)+index)+0.5f;
            return static_cast<double>((static_cast<float>(request.targetLeft)+
                source*request.nativeSampleScale)*scaleX)+translationX;
        }
        double SampleY(std::int32_t index) const noexcept {
            const float source=static_cast<float>(static_cast<std::int64_t>(request.y)+index)+0.5f;
            return static_cast<double>((static_cast<float>(request.targetTop)+
                source*request.nativeSampleScale)*scaleY)+translationY;
        }
    };
    std::vector<DepthReadback> depthReadbacks;
    bool hasFrame{};
    // Only Vulkan-owned resources remain live after CPU frame completion.
    // Wait for this fence before reusing the command buffer, mapped geometry,
    // image descriptors or temporary staging allocations. The CPU may build
    // the NEXT game frame while the GPU executes the previous submission.
    bool nativeSubmissionPending{};
    bool retainFrameDrawCommands{};

    explicit Storage(const EcstasyVulkanOptions& value):options(value)
    {
        try {Initialize();}
        catch(const std::exception& error) {
            platform::RecordSessionEvent("renderer.initialize.failed",error.what());
            Close();throw;
        } catch(...) {
            platform::RecordSessionEvent("renderer.initialize.failed","Unknown native renderer failure");
            Close();throw;
        }
    }
    ~Storage(){Close();}
    void ResetRecordingLanes()
    {
        for(auto& lane:recordingLanes) {
            lane.used=0;
        }
    }
    std::vector<NativeRecordingSlot*> AcquireRecordingBuffers(std::size_t count)
    {
        while(recordingLanes.size()<count) {
            recordingLanes.emplace_back();
            VkCommandPoolCreateInfo create{};create.sType=VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO;
            create.queueFamilyIndex=queueFamily;create.flags=VK_COMMAND_POOL_CREATE_TRANSIENT_BIT|VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
            try {
                vkRequired(vkCreateCommandPool(device,&create,nullptr,&recordingLanes.back().pool),
                    "vkCreateCommandPool(recording)");
            } catch(...) {recordingLanes.pop_back();throw;}
        }
        std::vector<NativeRecordingSlot*> result;result.reserve(count);
        for(std::size_t index=0;index<count;++index) {
            auto& lane=recordingLanes[index];
            if(lane.used==lane.buffers.size()) {
                // Retain the slot before allocation: an allocation exception
                // cannot leak a command-buffer handle outside its owner.
                lane.buffers.emplace_back();
                VkCommandBufferAllocateInfo allocate{};allocate.sType=VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
                allocate.commandPool=lane.pool;allocate.level=VK_COMMAND_BUFFER_LEVEL_SECONDARY;
                allocate.commandBufferCount=1;
                try {
                    vkRequired(vkAllocateCommandBuffers(device,&allocate,&lane.buffers.back().buffer),
                        "vkAllocateCommandBuffers(recording)");
                } catch(...) {lane.buffers.pop_back();throw;}
            }
            result.push_back(&lane.buffers[lane.used++]);
        }
        return result;
    }
    std::uint32_t MemoryType(std::uint32_t mask,VkMemoryPropertyFlags flags) const
    {
        for (std::uint32_t index=0;index<memoryProperties.memoryTypeCount;++index)
            if ((mask&(1u<<index)) && (memoryProperties.memoryTypes[index].propertyFlags&flags)==flags)return index;
        throw std::runtime_error("Vulkan device has no memory type with the required properties");
    }
    void Destroy(VkNativeBuffer& buffer) noexcept
    {
        if(&buffer==&glyphBounds)frameUploadCache.Invalidate();
        if(&buffer==&indirectCommands)indirectUploadCache.Invalidate();
        if(&buffer==&generatedStream)generatedUploadCache.Invalidate();
        if(buffer.buffer)recordingGeneration.fetch_add(1,std::memory_order_relaxed);
        if (buffer.mapped)vkUnmapMemory(device,buffer.memory);
        if (buffer.buffer)vkDestroyBuffer(device,buffer.buffer,nullptr);
        if (buffer.memory)vkFreeMemory(device,buffer.memory,nullptr);
        buffer={};
    }
    void Destroy(VkNativeImage& image) noexcept
    {
        if(image.image || image.view)recordingGeneration.fetch_add(1,std::memory_order_relaxed);
        if (image.view)vkDestroyImageView(device,image.view,nullptr);
        if (image.image)vkDestroyImage(device,image.image,nullptr);
        if (image.memory)vkFreeMemory(device,image.memory,nullptr);
        image={};
    }
    void ClearDecodedUploads() noexcept
    {
        for(auto& upload:decodedBeforeFence)Destroy(upload.preparedImage);
        decodedBeforeFence.clear();
    }
    void CreateBuffer(VkNativeBuffer& output,VkDeviceSize size,VkBufferUsageFlags usage,
        VkMemoryPropertyFlags memoryFlags=VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT|VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
        bool persistentMap=false,std::uint32_t permittedMemoryTypes=UINT32_MAX)
    {
        if(nativeGeneratedCommands && (usage&(VK_BUFFER_USAGE_VERTEX_BUFFER_BIT|VK_BUFFER_USAGE_INDEX_BUFFER_BIT|
            VK_BUFFER_USAGE_INDIRECT_BUFFER_BIT|static_cast<VkBufferUsageFlags>(VK_BUFFER_USAGE_2_PREPROCESS_BUFFER_BIT_EXT))))
            usage|=VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT;
        VkBufferCreateInfo create{};create.sType=VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
        create.size=std::max<VkDeviceSize>(size,4);create.usage=usage;create.sharingMode=VK_SHARING_MODE_EXCLUSIVE;
        VkBufferUsageFlags2CreateInfoKHR usage2{};usage2.sType=VK_STRUCTURE_TYPE_BUFFER_USAGE_FLAGS_2_CREATE_INFO_KHR;
        if(usage&static_cast<VkBufferUsageFlags>(VK_BUFFER_USAGE_2_PREPROCESS_BUFFER_BIT_EXT)) {
            usage2.usage=usage;create.pNext=&usage2;create.usage=0;
        }
        vkRequired(vkCreateBuffer(device,&create,nullptr,&output.buffer),"vkCreateBuffer");
        VkMemoryRequirements requirements{};vkGetBufferMemoryRequirements(device,output.buffer,&requirements);
        VkMemoryAllocateInfo allocation{};allocation.sType=VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
        allocation.allocationSize=requirements.size;
        allocation.memoryTypeIndex=MemoryType(requirements.memoryTypeBits&permittedMemoryTypes,memoryFlags);
        output.memoryType=allocation.memoryTypeIndex;
        VkMemoryAllocateFlagsInfo addressFlags{};addressFlags.sType=VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_FLAGS_INFO;
        if(usage&VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT) {
            addressFlags.flags=VK_MEMORY_ALLOCATE_DEVICE_ADDRESS_BIT;allocation.pNext=&addressFlags;
        }
        vkRequired(vkAllocateMemory(device,&allocation,nullptr,&output.memory),"vkAllocateMemory(buffer)");
        vkRequired(vkBindBufferMemory(device,output.buffer,output.memory,0),"vkBindBufferMemory");output.size=create.size;
        if(usage&VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT) {
            VkBufferDeviceAddressInfo info{};info.sType=VK_STRUCTURE_TYPE_BUFFER_DEVICE_ADDRESS_INFO;info.buffer=output.buffer;
            output.address=getBufferAddress(device,&info);Require(output.address!=0,"Native GPU buffer has no device address");
        }
        // The preceding frame fence protects the shared upload storage. A
        // persistent coherent mapping removes Vulkan mapping/driver calls
        // from every geometry-heavy frame without changing a single byte.
        if(persistentMap)vkRequired(vkMapMemory(device,output.memory,0,output.size,0,&output.mapped),
            "vkMapMemory(persistent buffer)");
    }
    bool UploadDrawData(VkNativeBuffer& target,VkNativeBuffer& staging,const void* source,
        VkDeviceSize bytes,VkDeviceSize maximum,VkBufferUsageFlags usage,
        VkAccessFlags access,VkPipelineStageFlags stages,const char* role,NativeDrawUploadCache* cache=nullptr)
    {
        Require(!nativeSubmissionPending,"Draw-data upload precedes retirement of its previous GPU reader");
        Require(source && bytes && bytes<=maximum && bytes<=std::numeric_limits<std::size_t>::max() && (bytes&3u)==0,
            "Draw-data upload exceeds its actual source or physical buffer range");
        const bool grew=target.size<bytes;
        if(grew) {
            Require(target.size<=maximum,"Retained draw-data capacity exceeds its physical limit");
            const auto extra=std::min(target.size/2,maximum-target.size);
            // A small frontend table may jump directly to a large race view.
            // Reserve against that new requirement too, so the next camera
            // movement does not immediately replace both allocations again.
            const auto requiredExtra=std::min(bytes/4,maximum-bytes);
            auto capacity=std::max(bytes+requiredExtra,target.size+extra);
            // Reserve the small race tables together at their first use.
            // The frontend keeps its 64KiB table; a full scene must not grow
            // both mapped/device buffers again as the first cars come into view.
            const VkDeviceSize reserve=(usage&VK_BUFFER_USAGE_INDIRECT_BUFFER_BIT)?256u*1024u:
                bytes>65536?1024u*1024u:65536u;
            capacity=std::max(capacity,std::min(reserve,maximum));
            const auto remainder=capacity&4095u;
            if(remainder)capacity+=std::min<VkDeviceSize>(4096-remainder,maximum-capacity);
            VkNativeBuffer replacement,upload;
            try {
                CreateBuffer(replacement,capacity,usage|(stagedDrawData?VK_BUFFER_USAGE_TRANSFER_DST_BIT:0),
                    drawDataMemoryFlags,!stagedDrawData);
                if(stagedDrawData)CreateBuffer(upload,capacity,VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
                    VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT|VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,true);
            }catch(...) {Destroy(replacement);Destroy(upload);throw;}
            Destroy(target);Destroy(staging);target=replacement;staging=upload;
            ++statistics.drawDataBufferGrowths;
            statistics.drawDataAllocationBytes+=capacity*(stagedDrawData?2u:1u);
            char detail[192]{};
            std::snprintf(detail,sizeof(detail),"role=%s placement=%s capacity=%llu required=%llu",
                role,stagedDrawData?"staged-device-local":
                    (drawDataMemoryFlags&VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT)?"local-coherent":"host-coherent",
                static_cast<unsigned long long>(capacity),static_cast<unsigned long long>(bytes));
            platform::RecordSessionEvent("renderer.draw_buffer",detail);
        }
        auto* mapped=stagedDrawData?staging.mapped:target.mapped;
        Require(mapped && (!stagedDrawData || staging.size>=bytes),"Draw-data upload lost its protected mapped source");
        std::array<VkBufferCopy,NativeDrawUploadCache::MaximumRanges> copies;
        std::uint32_t copyCount=1;copies[0]={0,0,bytes};
        statistics.drawDataRequestedBytes+=bytes;
        if(deltaDrawUploads && cache) {
            cache->Plan(source,static_cast<std::size_t>(bytes),grew);
            copyCount=static_cast<std::uint32_t>(cache->RangeCount());
            for(std::size_t index=0;index<copyCount;++index) {
                const auto& range=cache->RangeAt(index);
                copies[index]={range.offset,range.offset,range.bytes};
            }
        }
        for(std::uint32_t index=0;index<copyCount;++index) {
            const auto& copy=copies[index];
            std::memcpy(static_cast<std::byte*>(mapped)+copy.dstOffset,
                static_cast<const std::byte*>(source)+copy.srcOffset,static_cast<std::size_t>(copy.size));
            statistics.drawDataUploadBytes+=copy.size;
        }
        if(stagedDrawData && copyCount) {
            vkCmdCopyBuffer(commands,staging.buffer,target.buffer,copyCount,copies.data());
            VkBufferMemoryBarrier barrier{};barrier.sType=VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER;
            barrier.srcAccessMask=VK_ACCESS_TRANSFER_WRITE_BIT;barrier.dstAccessMask=access;
            barrier.srcQueueFamilyIndex=barrier.dstQueueFamilyIndex=VK_QUEUE_FAMILY_IGNORED;
            barrier.buffer=target.buffer;barrier.offset=0;barrier.size=bytes;
            vkCmdPipelineBarrier(commands,VK_PIPELINE_STAGE_TRANSFER_BIT,stages,0,0,nullptr,1,&barrier,0,nullptr);
        }
        if(deltaDrawUploads && cache)cache->Commit(source);
        return grew;
    }
    void EnsureDepthReadbackCapacity(VkDeviceSize required,VkDeviceSize maximum)
    {
        Require(!nativeSubmissionPending,"Depth storage reuse precedes its completed frame fence");
        Require(required && required<=maximum && required<=std::numeric_limits<std::size_t>::max(),
            "Native depth readback exceeds its actual target/request bound");
        if(depthStaging.size>=required) {
            Require(depthStaging.mapped,"Retained depth buffer lost its persistent mapping");
            return;
        }
        Require(depthStaging.size<=maximum,"Retained depth buffer exceeds its current attachment bound");
        const auto extra=std::min(depthStaging.size/2,maximum-depthStaging.size);
        const auto capacity=std::max(required,depthStaging.size+extra);
        VkNativeBuffer replacement;
        try {
            CreateBuffer(replacement,capacity,VK_BUFFER_USAGE_TRANSFER_DST_BIT,
                VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT|VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,true);
        } catch(...) {Destroy(replacement);throw;}
        // Keep the preceding allocation intact until creation/mapping succeeds.
        Destroy(depthStaging);depthStaging=replacement;
    }
    void CreateImage(VkNativeImage& output,std::uint32_t width,std::uint32_t height,VkFormat format,
        VkImageUsageFlags usage,VkImageAspectFlags aspect,std::uint32_t levels=1,
        VkSampleCountFlagBits imageSamples=VK_SAMPLE_COUNT_1_BIT)
    {
        VkImageCreateInfo create{};create.sType=VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO;
        create.imageType=VK_IMAGE_TYPE_2D;create.format=format;create.extent={width,height,1};
        create.mipLevels=levels;create.arrayLayers=1;create.samples=imageSamples;
        create.tiling=VK_IMAGE_TILING_OPTIMAL;create.usage=usage;create.sharingMode=VK_SHARING_MODE_EXCLUSIVE;
        vkRequired(vkCreateImage(device,&create,nullptr,&output.image),"vkCreateImage");
        VkMemoryRequirements requirements{};vkGetImageMemoryRequirements(device,output.image,&requirements);
        VkMemoryAllocateInfo allocation{};allocation.sType=VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
        allocation.allocationSize=requirements.size;
        allocation.memoryTypeIndex=MemoryType(requirements.memoryTypeBits,VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
        vkRequired(vkAllocateMemory(device,&allocation,nullptr,&output.memory),"vkAllocateMemory(image)");
        vkRequired(vkBindImageMemory(device,output.image,output.memory,0),"vkBindImageMemory");
        VkImageViewCreateInfo view{};view.sType=VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
        view.image=output.image;view.viewType=VK_IMAGE_VIEW_TYPE_2D;view.format=format;
        view.subresourceRange={aspect,0,levels,0,1};
        vkRequired(vkCreateImageView(device,&view,nullptr,&output.view),"vkCreateImageView");
    }
    void Barrier(VkImage image,VkImageLayout oldLayout,VkImageLayout newLayout,
        VkAccessFlags sourceAccess,VkAccessFlags destinationAccess,
        VkPipelineStageFlags sourceStage,VkPipelineStageFlags destinationStage,
        VkImageAspectFlags aspect=VK_IMAGE_ASPECT_COLOR_BIT,std::uint32_t levels=1,
        VkCommandBuffer recording=VK_NULL_HANDLE)
    {
        VkImageMemoryBarrier barrier{};barrier.sType=VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
        barrier.oldLayout=oldLayout;barrier.newLayout=newLayout;barrier.srcAccessMask=sourceAccess;
        barrier.dstAccessMask=destinationAccess;barrier.srcQueueFamilyIndex=VK_QUEUE_FAMILY_IGNORED;
        barrier.dstQueueFamilyIndex=VK_QUEUE_FAMILY_IGNORED;barrier.image=image;
        barrier.subresourceRange={aspect,0,levels,0,1};
        vkCmdPipelineBarrier(recording?recording:commands,sourceStage,destinationStage,0,0,nullptr,0,nullptr,1,&barrier);
    }
    void Destroy(VkDrawTexture& texture) noexcept
    {
        if(texture.descriptor)recordingGeneration.fetch_add(1,std::memory_order_relaxed);
        if(texture.image.view)++batchTextureGeneration;
        if(texture.descriptor)(void)vkFreeDescriptorSets(device,descriptorPool,1,&texture.descriptor);
        // Samplers remain owned by textureSamplers until all descriptors
        // and GPU readers have retired at device close.
        Destroy(texture.image);texture={};
    }
    VkSampler TextureSampler(const VkSamplerCreateInfo& create)
    {
        Require(create.sType==VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO && !create.pNext,
            "Texture sampler cache requires its complete native state");
        const auto bits=[](float value) {std::uint32_t word;std::memcpy(&word,&value,sizeof(word));return word;};
        const std::array<std::uint32_t,16> key{{create.flags,
            static_cast<std::uint32_t>(create.magFilter),static_cast<std::uint32_t>(create.minFilter),
            static_cast<std::uint32_t>(create.mipmapMode),static_cast<std::uint32_t>(create.addressModeU),
            static_cast<std::uint32_t>(create.addressModeV),static_cast<std::uint32_t>(create.addressModeW),
            bits(create.mipLodBias),create.anisotropyEnable,bits(create.maxAnisotropy),create.compareEnable,
            static_cast<std::uint32_t>(create.compareOp),bits(create.minLod),bits(create.maxLod),
            static_cast<std::uint32_t>(create.borderColor),create.unnormalizedCoordinates}};
        const auto found=textureSamplers.find(key);
        if(found!=textureSamplers.end())return found->second;
        VkSampler sampler{};
        vkRequired(vkCreateSampler(device,&create,nullptr,&sampler),"vkCreateSampler(texture state)");
        try {textureSamplers.emplace(key,sampler);}
        catch(...) {vkDestroySampler(device,sampler,nullptr);throw;}
        return sampler;
    }
    struct TextureUploadSlice {VkBuffer buffer{};VkDeviceSize offset{};};
    TextureUploadSlice StageTexture(const std::vector<std::uint8_t>& pixels)
    {
        Require(!nativeSubmissionPending,"Texture staging reuse precedes its completed frame fence");
        const auto bytes=static_cast<VkDeviceSize>(pixels.size());
        Require(bytes!=0,"Texture staging payload is empty");
        const auto alignment=std::max<VkDeviceSize>(4,properties.limits.optimalBufferCopyOffsetAlignment);
        for(auto& page:textureUploadPages) {
            const auto remainder=page.used%alignment;
            const auto offset=page.used+(remainder ? alignment-remainder:0);
            if(offset<=page.buffer.size && bytes<=page.buffer.size-offset) {
                Require(page.buffer.mapped,"Retained texture upload page lost its mapping");
                std::memcpy(static_cast<std::uint8_t*>(page.buffer.mapped)+offset,pixels.data(),pixels.size());
                page.used=offset+bytes;page.lastUse=std::chrono::steady_clock::now();
                return {page.buffer.buffer,offset};
            }
        }
        TextureUploadPage page;
        const auto capacity=std::max(textureUploadPageBytes,bytes);
        try {
            CreateBuffer(page.buffer,capacity,VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
                VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT|VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,true);
            textureUploadPages.push_back(page);
        } catch(...) {Destroy(page.buffer);throw;}
        ++statistics.textureStagingAllocations;
        auto& retained=textureUploadPages.back();
        std::memcpy(retained.buffer.mapped,pixels.data(),pixels.size());
        retained.used=bytes;retained.lastUse=std::chrono::steady_clock::now();
        return {retained.buffer.buffer,0};
    }
    void ClearFrameAllocations() noexcept
    {
        // Every caller has joined the actual previous fence (or device idle).
        // Presentation frequency must not shorten resource residency. Keep
        // one small mapped page for a later car/effect/animated texture; trim
        // only idle overflow pages, using elapsed time rather than frame count.
        const auto now=std::chrono::steady_clock::now();
        bool keptWarmPage=false;
        for(auto it=textureUploadPages.begin();it!=textureUploadPages.end();) {
            const bool warm=!keptWarmPage && it->buffer.size<=textureUploadPageBytes;
            if(warm)keptWarmPage=true;
            if(!warm && now-it->lastUse>std::chrono::seconds(2)) {Destroy(it->buffer);it=textureUploadPages.erase(it);}
            else {it->used=0;++it;}
        }
        depthReadbacks.clear();
    }
    std::uint32_t DepthPalette(const EcstasyDepthPalettePass& palette)
    {
        for(auto& cached:depthPaletteCache)
            if(cached.source==&palette && cached.gathered==gatherSerial)return cached.offset;
        auto* entry=&depthPaletteCache.front();
        bool matched=false;
        for(auto& cached:depthPaletteCache) {
            if(cached.valid && cached.colors==palette.palette) {entry=&cached;matched=true;break;}
            if(cached.gathered<entry->gathered)entry=&cached;
        }
        if(!matched) {
            entry->colors=palette.palette;entry->valid=true;
            for(std::size_t index=0;index<256;++index) {
                const auto paletteColor=entry->colors[index];
                entry->converted[index]={{static_cast<float>(paletteColor&255)/255.0f,
                    static_cast<float>((paletteColor>>8)&255)/255.0f,static_cast<float>((paletteColor>>16)&255)/255.0f,
                    static_cast<float>(paletteColor>>24)/128.0f}};
            }
        }
        if(entry->gathered!=gatherSerial || !matched) {
            Require(gatheredGlyphBounds.size()<=UINT32_MAX-256u,"Native palette table exceeds32-bit addressing");
            entry->offset=static_cast<std::uint32_t>(gatheredGlyphBounds.size());
            gatheredGlyphBounds.insert(gatheredGlyphBounds.end(),entry->converted.begin(),entry->converted.end());
        }
        entry->source=&palette;entry->gathered=gatherSerial;
        return entry->offset;
    }
    void BeginGather()
    {
        if(++gatherSerial==0) {
            for(auto& texture:textures)texture.validatedGather=0;
            for(auto& palette:depthPaletteCache)palette.gathered=0;
            ++gatherSerial;
        }
    }
    void PublishGpuTime()
    {
        if(!timestampQueries || !querySubmission)return;
        std::uint64_t ticks[2]{};
        // This path follows the already-required submission fence. Never add
        // WAIT_BIT or stall a current GPU frame merely to obtain diagnostics.
        const auto result=vkGetQueryPoolResults(device,timestampQueries,0,2,sizeof(ticks),ticks,
            sizeof(ticks[0]),VK_QUERY_RESULT_64_BIT);
        if(result==VK_NOT_READY)return;
        vkRequired(result,"vkGetQueryPoolResults(completed frame)");
        const auto mask=timestampValidBits==64 ? UINT64_MAX:(std::uint64_t{1}<<timestampValidBits)-1u;
        const auto elapsed=(ticks[1]-ticks[0])&mask;
        statistics.gpuMilliseconds=static_cast<double>(elapsed)*properties.limits.timestampPeriod/1000000.0;
        statistics.completedGpuFrame=querySubmission;
        statistics.gpuTimeAvailable=elapsed!=0 && std::isfinite(statistics.gpuMilliseconds);
    }
    bool RetireUnusedTextures(const VkNativeFrameTextureReferences& frameTextures)
    {
        // Called only after the prior GPU fence and command-buffer reset.
        // Residency follows the real loaded resource lifetime, rather than
        // one frame's visibility. Alternate environment views revisit live
        // textures; destroying them on every absent frame causes upload churn.
        // Borrowed movie planes have no independent owner and are retired
        // when absent. No expired TextureInfo pointer is dereferenced here.
        const auto& referenced=frameTextures.Get();
        const auto isReferenced=[&](const VkDrawTexture& texture) {
            return texture.backendNeutral || NativeTextureReferenced(referenced,{texture.source,texture.repeatedPadding});
        };
        Require(referenced.size()<=4096,"Frame exceeds the Vulkan descriptor allocation capacity");
        bool changed=false;
        for(auto at=textures.begin();at!=textures.end();) {
            if(isReferenced(*at)) {
                at->lastReferencedFrame=completedFrameSerial;++at;
            } else if(!at->OwnersAlive()) {Destroy(*at);at=textures.erase(at);changed=true;}
            else ++at;
        }
        std::size_t missing=referenced.size();
        for(const auto& texture:textures)if(!texture.backendNeutral && isReferenced(texture))--missing;
        // The existing native descriptor budget remains bounded. Only
        // unreferenced images may be evicted, oldest use first; a frame's
        // full actual resource set always fits before recording starts.
        while(textures.size()+missing>4096) {
            auto oldest=textures.end();
            for(auto at=textures.begin();at!=textures.end();++at)
                if(!isReferenced(*at) && (oldest==textures.end() ||
                    at->lastReferencedFrame<oldest->lastReferencedFrame))oldest=at;
            Require(oldest!=textures.end(),"Texture residency exceeds the actual frame budget");
            Destroy(*oldest);textures.erase(oldest);changed=true;
        }
        if(changed) {
            textureIndices.clear();textureIndices.reserve(textures.size());
            for(std::size_t index=0;index<textures.size();++index)if(!textures[index].backendNeutral)
                textureIndices.emplace(VkNativeTextureKey{textures[index].source,textures[index].repeatedPadding},index);
        }
        return changed;
    }
    void Destroy(VkDrawTarget& target) noexcept
    {
        if(target.framebuffer || target.descriptorPool || target.feedbackPool)
            recordingGeneration.fetch_add(1,std::memory_order_relaxed);
        if(target.feedbackPool)vkDestroyDescriptorPool(device,target.feedbackPool,nullptr);
        if(target.framebuffer)vkDestroyFramebuffer(device,target.framebuffer,nullptr);
        if(target.descriptorPool)vkDestroyDescriptorPool(device,target.descriptorPool,nullptr);
        if(target.sampler)vkDestroySampler(device,target.sampler,nullptr);
        if(target.magnifiedSampler)vkDestroySampler(device,target.magnifiedSampler,nullptr);
        if(target.reflectionSampleView)vkDestroyImageView(device,target.reflectionSampleView,nullptr);
        if(target.previousReflectionSampleView)vkDestroyImageView(device,target.previousReflectionSampleView,nullptr);
        Destroy(target.color);Destroy(target.depth);Destroy(target.previous);Destroy(target.feedback);target={};
    }
    void CreateSampledTarget(std::int32_t id,std::uint32_t width,std::uint32_t height);
    void InitializeSampledTargets();
    void CreateDepthSamplingPass();
    void CreateFogDepth(bool direct);
    void SetFogDepthReadable(bool readable);
    void CopyFogDepth();
    void CreateFocusTargets();
    void BlurFocus(const VkDrawBatch& batch);
    void CopyHistory(std::int32_t id,VkImage current,bool readableLayout);
    void CreateFeedback(std::int32_t id,const VkDrawTexture* source);
    void CopyFeedback(std::int32_t id);
    void CreateSmaa();
    void RenderSmaa();
    void DestroySmaa() noexcept;
    void RecordDepthTransfers(const std::vector<EcstasyDepthTransfer>& requests,
        const std::array<double,2>& displayTranslation);
    void PublishDepthTransfers();
    EcstasyVulkanColorReadback ReadColorTarget(std::int32_t targetId);
    void CloseTargets() noexcept
    {
        CloseGeneratedCommands();generatedRasterStates.clear();
        for(auto entry=pipelines.begin();entry!=pipelines.end();) {
            if(std::get<16>(entry->first)) {vkDestroyPipeline(device,entry->second,nullptr);entry=pipelines.erase(entry);}
            else ++entry;
        }
        lastPipeline=VK_NULL_HANDLE;
        recordingGeneration.fetch_add(1,std::memory_order_relaxed);
        // Every caller has drained the device before replacing these images.
        if(queueDispatch)queueDispatch->ResetPresentation();
        DestroySmaa();
        // A resize retires the actual depth image. A request for that image
        // cannot later be applied to a differently sized replacement.
        preparedFrame.valid=false;
        depthReadbacks.clear();Destroy(depthStaging);hasFrame=false;
        nativeSubmissionPending=false;
        for(auto& entry:renderedTargets)Destroy(entry.second);
        renderedTargets.clear();
        Destroy(fogDepth);fogSourceDescriptor=VK_NULL_HANDLE;
        Destroy(focusSource);Destroy(focusBlur);
        if (framebuffer)vkDestroyFramebuffer(device,framebuffer,nullptr);
        framebuffer=VK_NULL_HANDLE;
        if(postProcessFramebuffer)vkDestroyFramebuffer(device,postProcessFramebuffer,nullptr);
        postProcessFramebuffer=VK_NULL_HANDLE;
        if(depthSamplingFramebuffer)vkDestroyFramebuffer(device,depthSamplingFramebuffer,nullptr);
        depthSamplingFramebuffer=VK_NULL_HANDLE;
        Destroy(color);Destroy(depth);Destroy(multisampleColor);Destroy(multisampleDepth);
        if (swapchain)vkDestroySwapchainKHR(device,swapchain,nullptr);
        swapchain=VK_NULL_HANDLE;swapImages.clear();
    }
    void SavePipelineCache() noexcept;
    void Close() noexcept
    {
        if (device) {
            if(queueDispatch)queueDispatch->Stop();
            (void)vkDeviceWaitIdle(device);
            CloseGeneratedCommands();
            ClearDecodedUploads();
            ClearFrameAllocations();
            for(auto& page:textureUploadPages)Destroy(page.buffer);
            textureUploadPages.clear();Destroy(vertices);Destroy(indices);Destroy(indirectCommands);
            Destroy(residentVertices);Destroy(residentStaging);
            Destroy(residentIndices);Destroy(residentIndexStaging);
            Destroy(vertexStaging);Destroy(indexStaging);Destroy(glyphBounds);Destroy(trackUvBuffer);
            Destroy(residentTrackUv);Destroy(residentTrackUvStaging);
            Destroy(frameDataStaging);Destroy(indirectStaging);
            for(auto& texture:textures)Destroy(texture);
            textures.clear();
            for(const auto& sampler:textureSamplers)vkDestroySampler(device,sampler.second,nullptr);
            textureSamplers.clear();CloseTargets();
            SavePipelineCache();
            for (const auto& pipeline:pipelines)vkDestroyPipeline(device,pipeline.second,nullptr);
            pipelines.clear();lastPipeline=VK_NULL_HANDLE;
            if(pipelineCache)vkDestroyPipelineCache(device,pipelineCache,nullptr);
            if(timestampQueries)vkDestroyQueryPool(device,timestampQueries,nullptr);
            if(trackVertexShader)vkDestroyShaderModule(device,trackVertexShader,nullptr);
            if(trackFragmentShader)vkDestroyShaderModule(device,trackFragmentShader,nullptr);
            if(trackDescriptorPool)vkDestroyDescriptorPool(device,trackDescriptorPool,nullptr);
            if(trackPipelineLayout)vkDestroyPipelineLayout(device,trackPipelineLayout,nullptr);
            if(trackDescriptorLayout)vkDestroyDescriptorSetLayout(device,trackDescriptorLayout,nullptr);
            for(const auto& sampler:trackSamplers)vkDestroySampler(device,sampler.second,nullptr);
            trackSamplers.clear();trackDescriptors.clear();
            if(vertexShader)vkDestroyShaderModule(device,vertexShader,nullptr);
            if(fragmentShader)vkDestroyShaderModule(device,fragmentShader,nullptr);
            if(screenLinearFragmentShader)vkDestroyShaderModule(device,screenLinearFragmentShader,nullptr);
            if(batchVertexShader)vkDestroyShaderModule(device,batchVertexShader,nullptr);
            if(batchFragmentShader)vkDestroyShaderModule(device,batchFragmentShader,nullptr);
            if(particleVertexShader)vkDestroyShaderModule(device,particleVertexShader,nullptr);
            for(const auto& page:texturePages)if(page.pool)vkDestroyDescriptorPool(device,page.pool,nullptr);
            if(batchTextureLayout)vkDestroyDescriptorSetLayout(device,batchTextureLayout,nullptr);
            if(pipelineLayout)vkDestroyPipelineLayout(device,pipelineLayout,nullptr);
            if(descriptorPool)vkDestroyDescriptorPool(device,descriptorPool,nullptr);
            if(descriptorLayout)vkDestroyDescriptorSetLayout(device,descriptorLayout,nullptr);
            if(frameDescriptorPool)vkDestroyDescriptorPool(device,frameDescriptorPool,nullptr);
            if(frameDescriptorLayout)vkDestroyDescriptorSetLayout(device,frameDescriptorLayout,nullptr);
            if(renderPass)vkDestroyRenderPass(device,renderPass,nullptr);
            if(auxiliaryRenderPass)vkDestroyRenderPass(device,auxiliaryRenderPass,nullptr);
            if(resumeRenderPass)vkDestroyRenderPass(device,resumeRenderPass,nullptr);
            if(preserveRenderPass)vkDestroyRenderPass(device,preserveRenderPass,nullptr);
            if(postProcessRenderPass)vkDestroyRenderPass(device,postProcessRenderPass,nullptr);
            if(focusBlurRenderPass)vkDestroyRenderPass(device,focusBlurRenderPass,nullptr);
            if(multisampleRenderPass)vkDestroyRenderPass(device,multisampleRenderPass,nullptr);
            if(resumeMultisampleRenderPass)vkDestroyRenderPass(device,resumeMultisampleRenderPass,nullptr);
            if(depthSamplingRenderPass)vkDestroyRenderPass(device,depthSamplingRenderPass,nullptr);
            if(fence)vkDestroyFence(device,fence,nullptr);
            for(auto& lane:recordingLanes)if(lane.pool)vkDestroyCommandPool(device,lane.pool,nullptr);
            recordingLanes.clear();
            if(commandPool)vkDestroyCommandPool(device,commandPool,nullptr);
            vkDestroyDevice(device,nullptr);device=VK_NULL_HANDLE;
        }
        if(surface)vkDestroySurfaceKHR(instance,surface,nullptr);
        surface=VK_NULL_HANDLE;
        if(instance)vkDestroyInstance(instance,nullptr);
        instance=VK_NULL_HANDLE;
    }
    void Initialize();
    void CreateTargets();
    VkPipeline Pipeline(const VkDrawBatch& batch,bool samplingDepth=false);
    PipelineState DescribePipeline(const VkDrawBatch& batch,bool samplingDepth) const;
    VkPipeline CachedPipeline(const PipelineKey& key);
    VkPipeline CreatePipeline(const VkDrawBatch& batch,bool samplingDepth,const PipelineState& state) const;
    void UploadTexture(const TextureInfo& texture,std::size_t index,bool repeatedPadding);
    std::size_t UnusedTrackTextureBinding();
    void FlushTextureCopies();
    void DecodeUploadsBeforeFence(const VkNativeFrameTextureReferences& frameTextures);
    void PrepareDecodedImages();
    // Reused across frames. Input commands belong to the sealed source frame;
    // workers only read that frame and write disjoint completed vertex slots.
    std::vector<VkSolidStripJob> nativeStripJobs;
    VkNativeFrameShading nativeFrameShading;
    std::vector<VkNativeStripWorkRange> nativeWorkRanges;
    void Gather(const EcstasyFrame& frame,
        std::vector<VkVertex>& output,std::vector<std::uint32_t>& elementIndices,
        std::vector<VkDrawBatch>& batches);
    EcstasyNativeMirrorPresentation MirrorPresentation(const EcstasyFrame& frame) const;
    bool CanGatherBeforeCompletion(const EcstasyFrame& frame,
        const EcstasyNativeMirrorPresentation& mirror,const VkNativeFrameTextureReferences& frameTextures);
    bool PlanDraws();
    void BeginRecordedCommands();
    bool RenderPreparedImage();
    void SubmitRecordedCommands();
    VkNativeQueueDispatch::Source PresentationSource() const {
        return {color.image,options.width,options.height,options.logicalWidth,options.logicalHeight,
            presentationExtent,presentationGeneration};
    }
    void RefreshQueueState() {
        queueDispatch->CheckStatus();
        const auto recreate=queueDispatch->RecreateAt();
        if(recreate>handledRecreate) {
            handledRecreate=recreate;queueNeedsRecreation=true;
        }
    }
    void DrainQueue() {queueDispatch->Drain();RefreshQueueState();}
    void WaitSceneFence(VkFence waited,const char* action) {
        VkResult result;
        do {
#ifdef _WIN32
            if(options.nativeWindow) {
                MSG message{};(void)PeekMessageW(&message,nullptr,0,0,PM_NOREMOVE|PM_QS_SENDMESSAGE);
            }
#endif
            result=vkWaitForFences(device,1,&waited,VK_TRUE,100000u);
            RefreshQueueState();
        }while(result==VK_TIMEOUT);
        vkRequired(result,action);
    }
    void CollectQueueResults();
    std::uint32_t AddBatchTexture(std::uint32_t page,std::size_t texture);
    std::uint32_t AddBatchTarget(std::uint32_t page,const VkDrawBatch& batch);
    void BuildGeneratedCommands();
    void RecordGeneratedCommands(std::size_t target,const GeneratedRange& range,bool preprocess=false);
    void CloseGeneratedCommands() noexcept;
    void UploadBatchTextures();
    void PrepareDrawPipelines(const VkFogDepthPlan& mainFogPlan);
    std::vector<VkNativeTextureKey> gatheredTextureKeys;
    void RemapGatheredTextures(std::vector<VkDrawBatch>& batches) const;
    bool Render(EcstasyFrame* frame);
};

} // namespace hp2
#endif // HP2_ENABLE_VULKAN
