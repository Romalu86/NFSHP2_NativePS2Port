#include "indep/inc/Texture.hpp"
#include "bware/inc/bWare.hpp"
#include "bware/inc/bMath.hpp"

namespace hp2 {

// Complete PAL100A50..100AB0. Both integer conversions retain the engine's
// original rounding rule; fmod/fract would change negative and half values.
float TextureInfo::GetScroll(float time,float rate,std::int32_t mode,float interval)
{
    if (!mode)return 0.0f;
    if (mode==2) {
        Require(interval!=0.0f,"Texture discrete scroll interval is zero");
        time=static_cast<float>(convertFloatToInt32(time/interval));
    }
    const float distance=time*rate;
    return distance-static_cast<float>(convertFloatToInt32(distance));
}

// PAL100AF8/100B40/100B98 operate on the retained 32-bit pixel stream.
// They neither decode a second texture nor modify the palette or alpha
// while replacing colour. Native extents validate the caller's allocation.
void TextureInfo::GetAlphaChannel(std::uint8_t* output,std::size_t outputBytes) const
{
    if (pixelBytes<4)return;
    const auto count=static_cast<std::size_t>(pixelBytes)/4;
    Require(output && outputBytes>=count && pixels.Data() && pixels.size>=count*4,
        "Texture alpha channel exceeds its actual pixel/output storage");
    const auto* input=pixels.Data();
    for (std::size_t index=0;index<count;++index)output[index]=input[index*4+3];
}

void TextureInfo::SetColourChannel(const std::uint8_t* input,std::size_t inputBytes)
{
    if (pixelBytes<4)return;
    const auto count=static_cast<std::size_t>(pixelBytes)/4;
    Require(input && inputBytes>=count*3 && pixels.MutableData() && pixels.size>=count*4,
        "Texture colour update exceeds its actual pixel/input storage");
    auto* output=pixels.MutableData();
    for (std::size_t index=0;index<count;++index) {
        output[index*4]=input[index*3];
        output[index*4+1]=input[index*3+1];
        output[index*4+2]=input[index*3+2];
    }
}

void TextureInfo::GetColourChannel(std::uint8_t* output,std::size_t outputBytes) const
{
    if (pixelBytes<4)return;
    const auto count=static_cast<std::size_t>(pixelBytes)/4;
    Require(output && outputBytes>=count*3 && pixels.Data() && pixels.size>=count*4,
        "Texture colour channel exceeds its actual pixel/output storage");
    const auto* input=pixels.Data();
    for (std::size_t index=0;index<count;++index) {
        output[index*3]=input[index*4];
        output[index*3+1]=input[index*4+1];
        output[index*3+2]=input[index*4+2];
    }
}

} // namespace hp2

// Native PC adaptation of the corresponding original rendering boundary.
#include "inc/EcstasyE.hpp"
#include "bware/inc/bChunk.hpp"
namespace hp2 {
std::vector<std::uint8_t> DecodeTextureMipRgba(const TextureInfo& texture,
    std::uint32_t level,std::size_t sourceOffset,std::size_t sourceBytes,
    std::uint32_t& width,std::uint32_t& height,bool repeatedPadding)
{
    const auto* descriptor=texture.descriptor;
    Require(descriptor && descriptor->authoredRecord && descriptor->authoredRecordSize>=164,
        "Vulkan upload lacks the final TextureInfo descriptor");
    const auto* wire=descriptor->authoredRecord;
    const std::uint32_t authoredWidth=ReadU16(wire+0x24)>>level,authoredHeight=ReadU16(wire+0x26)>>level;
    Require(wire[0x48]<=14 && wire[0x49]<=14,"Invalid authored texture log dimensions");
    Require(level<=wire[0x48] && level<=wire[0x49],"Authored mip exceeds its texture dimensions");
    width=(1u<<wire[0x48])>>level;height=(1u<<wire[0x49])>>level;
    Require(authoredWidth && authoredHeight && authoredWidth<=width && authoredHeight<=height,
        "Invalid authored texture dimensions");
    const auto count=static_cast<std::size_t>(authoredWidth)*authoredHeight;
    const auto* source=texture.pixels.Data();const auto* palette=texture.palette.Data();
    const auto psm=wire[0x4a],palettePsm=wire[0x4b];
    Require(source && sourceOffset<=texture.pixels.size && sourceBytes<=texture.pixels.size-sourceOffset,
        "Vulkan upload has no complete retained authored mip");
    // A declared view length alone is not proof of retained file bytes.
    // Validate this mip against the physical allocation as well, before any
    // memcpy (a malformed mod can otherwise declare a full chain over level0).
    if(!texture.pixels.borrowed && texture.pixels.owner) {
        const auto extent=texture.pixels.owner->Size();
        Require(texture.pixels.offset<=extent && sourceOffset<=extent-texture.pixels.offset &&
            sourceBytes<=extent-texture.pixels.offset-sourceOffset,
            "Texture mip view exceeds its physical pixel owner");
    }
    source+=sourceOffset;
    // The ordinary PAL109990 downloader chooses a preconverted32-bit stream
    // when this mip's byte55+4*level is nonzero (109CF0..109D20). The static108BB8
    // helper does not take that branch. TEX0 retains the original PSM and
    // power-of-two dimensions (10ABC0). Decode directly into a native image;
    // no console memory, command interpreter or emulated graphics state.
    const std::size_t required=psm==0 || psm==1 ? count*4 : psm==0x13 ? count : psm==0x14 ? (count+1)/2 : 0;
    Require(required && required<=sourceBytes,
        "Vulkan texture format is unsupported or its final pixel extent is truncated");
    std::size_t paletteColors{};
    if (psm==0x13 || psm==0x14) {
        // PAL109B80..109BE0 transfers the authored byte count at+3C.
        // Shipped PSMT8 textures can use only32 RGBA colors (128 bytes).
        // Validate that actual palette and each referenced entry; unused
        // entries need no fabricated colors or full256-entry allocation.
        Require(palette && palettePsm==0 && texture.paletteBytes>0 &&
            !(texture.paletteBytes%4) && texture.palette.size>=static_cast<std::size_t>(texture.paletteBytes),
            "Vulkan indexed texture requires its authored RGBA32 palette");
        paletteColors=static_cast<std::size_t>(texture.paletteBytes)/4u;
    }
    const auto bufferWidth=wire[0x54+4*level];
    const bool converted=wire[0x55+4*level]!=0;
    if(converted)Require((psm==0x13 || psm==0x14) && bufferWidth>=2 &&
        !(bufferWidth&1u) && !(authoredWidth&1u) &&
        authoredHeight%(psm==0x14 ? 4u:2u)==0,
        "Unsupported authored preconverted texture extent");
    // Each table entry names a physical block, not mutable runtime state.
    // GS manual6.0 sections8.3.1/8.3.3/8.3.4 supply the pixel layout.
    static constexpr std::uint8_t blocks4[8][4]={
        {0,2,8,10},{1,3,9,11},{4,6,12,14},{5,7,13,15},
        {16,18,24,26},{17,19,25,27},{20,22,28,30},{21,23,29,31}};
    static constexpr std::uint8_t blocks8[4][8]={
        {0,1,4,5,16,17,20,21},{2,3,6,7,18,19,22,23},
        {8,9,12,13,24,25,28,29},{10,11,14,15,26,27,30,31}};
    // Authored UVs use TEX0's power-of-two extent even when the uploaded
    // rectangle is smaller. Preserve the retained texels before extending
    // only repeated axes below; clamp-only padding remains transparent.
    std::vector<std::uint8_t> rgba(static_cast<std::size_t>(width)*height*4);
    if(psm==0 || psm==1) {
        // These retained mips already contain authored row-major RGBA words.
        // Do not divide/modulo and rediscover the same format for every texel.
        // Padding remains zero until the unchanged repeat extension below.
        const auto sourceRow=static_cast<std::size_t>(authoredWidth)*4;
        const auto destinationRow=static_cast<std::size_t>(width)*4;
        if(psm==0 && authoredWidth==width)std::memcpy(rgba.data(),source,count*4);
        else for(std::size_t y=0;y<authoredHeight;++y) {
            auto* destination=rgba.data()+y*destinationRow;
            const auto* row=source+y*sourceRow;
            if(psm==0)std::memcpy(destination,row,sourceRow);
            else for(std::size_t x=0;x<authoredWidth;++x) {
                std::uint32_t word;std::memcpy(&word,row+x*4,sizeof(word));
                word=(word&0x00ffffffu)|0x80000000u;
                std::memcpy(destination+x*4,&word,sizeof(word));
            }
        }
    } else {
        const auto decodeIndexed=[&](auto fourBitTag) {
            constexpr bool fourBit=decltype(fourBitTag)::value;
            constexpr std::uint32_t blockWidth=fourBit?32u:16u,pageHeight=fourBit?128u:64u;
            constexpr std::size_t colors=fourBit?16u:256u;
            std::array<std::uint32_t,colors> colorWords{};
            std::array<bool,colors> valid{};
            for(std::size_t raw=0;raw<colors;++raw) {
                auto index=raw;
                if constexpr(!fourBit) {
                    if(!texture.palette.nativeLinearPalette)
                        index=(index&~std::size_t{24})|((index&8u)<<1)|((index&16u)>>1);
                }
                if(index<paletteColors) {
                    std::memcpy(&colorWords[raw],palette+index*4,4);valid[raw]=true;
                }
            }
            const bool completePalette=paletteColors>=colors;
            if(!converted) {
                for(std::size_t y=0;y<authoredHeight;++y) {
                    const auto first=y*authoredWidth;
                    auto* row=rgba.data()+y*static_cast<std::size_t>(width)*4;
                    for(std::size_t x=0;x<authoredWidth;++x) {
                        const auto pixel=first+x;
                        const auto index=fourBit ? (source[pixel/2]>>((pixel&1u)*4u))&15u:source[pixel];
                        if(!completePalette)Require(valid[index],"Vulkan indexed pixel exceeds its authored palette");
                        std::memcpy(row+x*4,&colorWords[index],4);
                    }
                }
                return;
            }
            // The exporter layout inside one block repeats at every block.
            // Calculate it once per mip (at most4KiB of hot offsets), not once
            // per texel. Keep the exact bounds guard and authored CLUT mapping.
            std::array<std::size_t,blockWidth*16> offsets{};
            for(std::uint32_t y=0;y<16;++y)for(std::uint32_t x=0;x<blockWidth;++x) {
                const auto column=y/4u,cy=y%4u;
                const auto word=(x&1u)+((cy&1u)<<1u)+((x&2u)<<1u)+
                    ((((x>>2u)&1u)^(cy>>1u)^(column&1u))<<3u);
                const auto lane=(x/8u)*2u+cy/2u;
                const auto sx=(word&1u)+((word>>1u)&6u),sy=column*2u+((word>>1u)&1u);
                const auto byte=(static_cast<std::size_t>(sy)*(authoredWidth/2u)+sx)*4u+
                    (fourBit?lane/2u:lane);
                offsets[y*blockWidth+x]=(byte<<1u)|(fourBit?(lane&1u):0u);
            }
            const auto pages=static_cast<std::uint32_t>(bufferWidth)/2u;
            for(std::uint32_t y=0;y<authoredHeight;++y) {
                auto* row=rgba.data()+static_cast<std::size_t>(y)*width*4;
                const auto* local=offsets.data()+(y%16u)*blockWidth;
                for(std::uint32_t x=0;x<authoredWidth;x+=blockWidth) {
                    const auto page=x/128u+(y/pageHeight)*pages;
                    const auto block=fourBit?blocks4[(y%128u)/16u][(x%128u)/32u]:
                        blocks8[(y%64u)/16u][(x%128u)/16u];
                    const auto bx=(block&1u)|((block>>1u)&2u)|((block>>2u)&4u);
                    const auto by=((block>>1u)&1u)|((block>>2u)&2u);
                    const auto sx=(page%pages)*64u+bx*8u,sy=(page/pages)*32u+by*8u;
                    const auto base=(static_cast<std::size_t>(sy)*(authoredWidth/2u)+sx)*4u;
                    const auto end=std::min(blockWidth,authoredWidth-x);
                    for(std::uint32_t at=0;at<end;++at) {
                        const auto encoded=local[at],byte=base+(encoded>>1u);
                        Require(byte<required,"Preconverted texture addresses outside its actual authored mip");
                        const auto index=fourBit ? (source[byte]>>((encoded&1u)*4u))&15u:source[byte];
                        if(!completePalette)Require(valid[index],"Vulkan indexed pixel exceeds its authored palette");
                        std::memcpy(row+(x+at)*4,&colorWords[index],4);
                    }
                }
            }
        };
        if(psm==0x14)decodeIndexed(std::true_type{});else decodeIndexed(std::false_type{});
    }
    // Native PC texture conversion: bilinear/mip sampling at a repeated
    // NPOT edge must not mix the last authored texel with fabricated RGBA0.
    // RIVER_TOP is384 wide in a512-wide TEX0 domain. Extend its repeat using
    // actual decoded texels, including their original alpha, at EVERY mip.
    // This replaces console allocation aliases with a defined native image;
    // it does not reconstruct GS memory or change UVs/filter/material state.
    const bool repeatS=authoredWidth<width && (wire[0x4c]&1u)!=0;
    const bool repeatT=authoredHeight<height && (wire[0x4c]&2u)!=0;
    if(repeatedPadding) {
        const auto stride=static_cast<std::size_t>(width)*4;
        if(repeatS)for(std::uint32_t y=0;y<authoredHeight;++y) {
            auto* row=rgba.data()+y*stride;
            for(std::uint32_t x=authoredWidth;x<width;x+=authoredWidth)
                std::memcpy(row+static_cast<std::size_t>(x)*4,row,
                    static_cast<std::size_t>(std::min(authoredWidth,width-x))*4);
        }
        if(repeatT)for(std::uint32_t y=authoredHeight;y<height;++y)
            std::memcpy(rgba.data()+y*stride,rgba.data()+(y%authoredHeight)*stride,
                static_cast<std::size_t>(repeatS?width:authoredWidth)*4);
    }
    return rgba;
}

} // namespace hp2

#ifdef HP2_ENABLE_VULKAN
namespace hp2 {
namespace {
void DecodeTextureUpload(VkDecodedTexture& upload)
{
    const auto& texture=*upload.key.source;
    const auto* wire=texture.descriptor ? texture.descriptor->authoredRecord:nullptr;
    Require(wire && texture.descriptor->authoredRecordSize>=164,"Vulkan mip upload lost its TextureInfo");
    const auto levels=static_cast<std::uint32_t>(wire[0x6e])+1u;
    Require(levels<=7 && wire[0x6f]<=1 && wire[0x70]<=5 && wire[0x71]<=3,
        "TextureInfo contains unsupported original mip/filter fields");
    const auto baseBytes=static_cast<std::size_t>(ReadU32(wire+0x44));
    Require(baseBytes,"Original texture downloader has an empty base level");
    upload.copies.reserve(levels);
    for(std::uint32_t level=0;level<levels;++level) {
        // FillVramWithTextures109C38/109EAC advances through the exact
        // released mip tails. Never synthesize smaller images from level0.
        const auto bytes=baseBytes>>(2u*level);
        std::uint32_t levelWidth{},levelHeight{};
        auto rgba=DecodeTextureMipRgba(texture,level,upload.sourceBytes,bytes,levelWidth,levelHeight,upload.key.repeatedPadding);
        if(!level) {upload.width=levelWidth;upload.height=levelHeight;}
        VkBufferImageCopy copy{};copy.bufferOffset=upload.pixels.size();
        copy.imageSubresource={VK_IMAGE_ASPECT_COLOR_BIT,level,0,1};copy.imageExtent={levelWidth,levelHeight,1};
        upload.copies.push_back(copy);upload.pixels.insert(upload.pixels.end(),rgba.begin(),rgba.end());
        upload.sourceBytes+=bytes;
    }
}
}

void EcstasyVulkanDevice::Storage::DecodeUploadsBeforeFence(const VkNativeFrameTextureReferences& frameTextures)
{
    const auto cpus=static_cast<std::size_t>(NativeSceneEffectiveHardwareConcurrency());
    // Enough independent payloads to feed the available CPUs on a cold
    // scene, with a fixed upper memory bound. Small CPU budgets retain the
    // former 4 MiB floor; this is temporary decoded data, not a texture LOD.
    std::size_t remaining=std::max<std::size_t>(4u*1024u*1024u,
        std::min<std::size_t>(32u*1024u*1024u,cpus*2u*1024u*1024u));
    for(const auto& key:frameTextures.Get()) {
        const auto found=textureIndices.find(key);
        if(found!=textureIndices.end()) {
            auto& resident=textures[found->second];
            if(resident.validatedGather==gatherSerial)continue;
            ++statistics.textureValidations;
            if(resident.Matches(*key.source)) {resident.validatedGather=gatherSerial;continue;}
        }
        // The complete authored mip chain fits within six bytes per base
        // texel after decoding. Bound the extra CPU storage on small GPUs.
        const auto* wire=key.source->descriptor->authoredRecord;
        const auto bytes=std::size_t{6}<<(unsigned(wire[0x48])+unsigned(wire[0x49]));
        if(bytes>remaining)continue;
        remaining-=bytes;
        auto& upload=decodedBeforeFence.emplace_back();
        upload.key=key;
        upload.prepareImage=found==textureIndices.end();
    }
    RunNativeSceneJobs(decodedBeforeFence.size(),[&](std::size_t index) {
        auto& upload=decodedBeforeFence[index];
        try {DecodeTextureUpload(upload);}
        catch(...) {upload.failure=std::current_exception();}
    },2);
}

void EcstasyVulkanDevice::Storage::PrepareDecodedImages()
{
    Require(!nativeSubmissionPending,"Cold image allocation precedes retirement of previous GPU readers");
    std::vector<std::size_t> pending;
    for(std::size_t index=0;index<decodedBeforeFence.size();++index)
        if(decodedBeforeFence[index].prepareImage && !decodedBeforeFence[index].failure)pending.push_back(index);
    // Called only after unused images have retired. Parallel allocations do
    // not overlap resources which the original owner was about to release.
    // VkDevice objects are independent; no queue/pool/map is shared here.
    RunNativeSceneJobs(pending.size(),[&](std::size_t index) {
        auto& upload=decodedBeforeFence[pending[index]];
        try {
            CreateImage(upload.preparedImage,upload.width,upload.height,VK_FORMAT_R8G8B8A8_UNORM,
                VK_IMAGE_USAGE_TRANSFER_DST_BIT|VK_IMAGE_USAGE_SAMPLED_BIT,VK_IMAGE_ASPECT_COLOR_BIT,
                static_cast<std::uint32_t>(upload.copies.size()));
        }catch(...) {Destroy(upload.preparedImage);upload.failure=std::current_exception();}
    },2);
}

void EcstasyVulkanDevice::Storage::UploadTexture(const TextureInfo& texture,std::size_t index,bool repeatedPadding)
{
    Require(!nativeSubmissionPending,"Texture upload cannot replace an in-flight native image");
    Require(index<textures.size() && textures.size()<=4096,"Frame exceeds the Vulkan descriptor allocation capacity");
    const VkNativeTextureKey key{&texture,repeatedPadding};
    auto ready=std::find_if(decodedBeforeFence.begin(),decodedBeforeFence.end(),
        [&](const VkDecodedTexture& decoded){return decoded.key==key;});
    VkDecodedTexture decoded;
    struct RetirePreparedImage {
        Storage& owner;VkDecodedTexture& decoded;
        ~RetirePreparedImage(){owner.Destroy(decoded.preparedImage);}
    } retire{*this,decoded};
    if(ready==decodedBeforeFence.end()) {
        decoded.key=key;
        DecodeTextureUpload(decoded);
    } else {
        if(ready->failure)std::rethrow_exception(ready->failure);
        decoded=std::move(*ready);
        ready->preparedImage={};
        ready->key={};
    }
    auto& pixels=decoded.pixels;
    auto& copies=decoded.copies;
    const auto width=decoded.width,height=decoded.height,levels=static_cast<std::uint32_t>(copies.size());
    const auto* wire=texture.descriptor->authoredRecord;
    auto& target=textures[index];
    // A decoded movie frame or changed CLUT is new content in the same
    // image shape. The preceding fence completed before Gather; update its
    // pixels in place instead of destroying image/memory/samplers and
    // descriptor every frame. Descriptor changes still rebuild all state.
    const bool reuse=target.uploadCompleted && target.image.image && target.width==width &&
        target.height==height && target.levels==levels &&
        std::memcmp(wire,target.sourceDescriptor.data(),target.sourceDescriptor.size())==0;
    if(!reuse) {
        Destroy(target);target.width=width;target.height=height;target.levels=levels;
        if(decoded.preparedImage.image) {target.image=decoded.preparedImage;decoded.preparedImage={};}
        else CreateImage(target.image,width,height,VK_FORMAT_R8G8B8A8_UNORM,
            VK_IMAGE_USAGE_TRANSFER_DST_BIT|VK_IMAGE_USAGE_SAMPLED_BIT,VK_IMAGE_ASPECT_COLOR_BIT,levels);

    }
    target.source=&texture;target.repeatedPadding=repeatedPadding;target.uploadCompleted=false;
    const auto upload=StageTexture(pixels);
    for(auto& copy:copies)copy.bufferOffset+=upload.offset;
    ++statistics.textureUploads;statistics.textureUploadBytes+=pixels.size();
    Require(textureCopyRegions.size()<=UINT32_MAX-copies.size(),"Texture copy regions exceed native command addressing");
    const auto first=static_cast<std::uint32_t>(textureCopyRegions.size());
    textureCopyRegions.insert(textureCopyRegions.end(),copies.begin(),copies.end());
    textureCopies.push_back({index,target.image.image,upload.buffer,first,levels,levels,reuse});
    if(!reuse) {
    VkSamplerCreateInfo sampler{};sampler.sType=VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO;
    // MMIN3 is nearest texel with linear mip interpolation, whereas MMIN4
    // is bilinear texel with nearest mip. Bit0 alone is not the texel filter.
    const auto minification=wire[0x70];
    sampler.magFilter=sampler.minFilter=minification==1 || minification>=4 ? VK_FILTER_LINEAR:VK_FILTER_NEAREST;
    sampler.mipmapMode=minification==3 || minification==5 ? VK_SAMPLER_MIPMAP_MODE_LINEAR:VK_SAMPLER_MIPMAP_MODE_NEAREST;
    // PAL108CC0 constructs CLAMP from the inverses of descriptor4C bits0/1.
    sampler.addressModeU=(wire[0x4c]&1u) ? VK_SAMPLER_ADDRESS_MODE_REPEAT:VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    sampler.addressModeV=(wire[0x4c]&2u) ? VK_SAMPLER_ADDRESS_MODE_REPEAT:VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    sampler.addressModeW=VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;sampler.maxLod=static_cast<float>(levels-1u);
    if(options.textureFilter!=EcstasyTextureFilter::Authored) {
        sampler.magFilter=sampler.minFilter=VK_FILTER_LINEAR;
        sampler.mipmapMode=options.textureFilter==EcstasyTextureFilter::Bilinear ?
            VK_SAMPLER_MIPMAP_MODE_NEAREST:VK_SAMPLER_MIPMAP_MODE_LINEAR;
        if(options.textureFilter==EcstasyTextureFilter::Anisotropic && actualAnisotropy>1.0f) {
            sampler.anisotropyEnable=VK_TRUE;sampler.maxAnisotropy=actualAnisotropy;
        }
    }
    target.sampler=TextureSampler(sampler);
    sampler.magFilter=sampler.minFilter=wire[0x6f] ? VK_FILTER_LINEAR:VK_FILTER_NEAREST;
    sampler.mipmapMode=VK_SAMPLER_MIPMAP_MODE_NEAREST;sampler.maxLod=0;sampler.anisotropyEnable=VK_FALSE;
    target.magnifiedSampler=TextureSampler(sampler);
    sampler.magFilter=sampler.minFilter=VK_FILTER_LINEAR;
    target.uiSampler=TextureSampler(sampler);
    VkDescriptorSetAllocateInfo allocation{};allocation.sType=VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
    allocation.descriptorPool=descriptorPool;allocation.descriptorSetCount=1;allocation.pSetLayouts=&descriptorLayout;
    vkRequired(vkAllocateDescriptorSets(device,&allocation,&target.descriptor),"vkAllocateDescriptorSets");
    const VkDescriptorImageInfo images[]={{target.sampler,target.image.view,VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL},
        {target.magnifiedSampler,target.image.view,VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL},
        {target.uiSampler,target.image.view,VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL}};
    VkWriteDescriptorSet writes[3]{};
    for(std::uint32_t i=0;i<3;++i) {
        auto& write=writes[i];write.sType=VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;write.dstSet=target.descriptor;
        write.dstBinding=i;write.descriptorCount=1;write.descriptorType=VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
        write.pImageInfo=images+i;
    }
    WriteDescriptors(3,writes);
    }
    // Only the bytes actually consumed by DecodeTextureMipRgba are retained.
    // Include every authored mip; in-place changes to a tail must invalidate
    // the cache even when its base remains byte-identical.
    const auto psm=wire[0x4a];
    target.sourcePixels.assign(texture.pixels.Data(),texture.pixels.Data()+decoded.sourceBytes);
    target.sourcePaletteBytes=texture.paletteBytes;
    if(psm==0x13 || psm==0x14)
        target.sourcePalette.assign(texture.palette.Data(),texture.palette.Data()+static_cast<std::size_t>(texture.paletteBytes));
    std::copy_n(wire,target.sourceDescriptor.size(),target.sourceDescriptor.begin());
    target.CaptureOwners(texture);
    target.lastReferencedFrame=completedFrameSerial;

}

std::size_t EcstasyVulkanDevice::Storage::UnusedTrackTextureBinding()
{
    const auto existing=std::find_if(textures.begin(),textures.end(),[](const auto& value){return value.backendNeutral;});
    if(existing!=textures.end())return std::size_t(existing-textures.begin());
    Require(!nativeSubmissionPending && textures.size()<4096,"Unused PC-track descriptor exceeds native image budget");
    const auto index=textures.size();auto& target=textures.emplace_back();
    target.backendNeutral=true;target.width=target.height=target.levels=1;
    CreateImage(target.image,1,1,VK_FORMAT_R8G8B8A8_UNORM,
        VK_IMAGE_USAGE_TRANSFER_DST_BIT|VK_IMAGE_USAGE_SAMPLED_BIT,VK_IMAGE_ASPECT_COLOR_BIT,1);
    // Vulkan requires valid bindings even when a source shader does not read
    // them. This device-owned image has no TextureInfo, catalogue key or
    // exported asset and cannot replace a missing authored TAR.
    const auto upload=StageTexture(std::vector<std::uint8_t>{255,255,255,255});
    VkBufferImageCopy copy{};copy.bufferOffset=upload.offset;copy.imageSubresource={VK_IMAGE_ASPECT_COLOR_BIT,0,0,1};
    copy.imageExtent={1,1,1};const auto first=static_cast<std::uint32_t>(textureCopyRegions.size());
    textureCopyRegions.push_back(copy);textureCopies.push_back({index,target.image.image,upload.buffer,first,1,1,false});
    ++statistics.textureUploads;statistics.textureUploadBytes+=4;return index;
}

void EcstasyVulkanDevice::Storage::FlushTextureCopies()
{
    if(textureCopies.empty())return;
    Require(!nativeSubmissionPending,"Texture copy batch precedes its previous GPU reader fence");
    textureUploadBarriers.clear();textureUploadBarriers.reserve(textureCopies.size());
    bool reused=false;
    for(const auto& copy:textureCopies) {
        Require(copy.texture<textures.size() && textures[copy.texture].image.image==copy.image &&
            copy.first<=textureCopyRegions.size() && copy.count<=textureCopyRegions.size()-copy.first,
            "Texture copy batch lost its actual image/staging-region owner");
        VkImageMemoryBarrier barrier{};barrier.sType=VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
        barrier.srcAccessMask=copy.reuse?VK_ACCESS_SHADER_READ_BIT:0;
        barrier.dstAccessMask=VK_ACCESS_TRANSFER_WRITE_BIT;
        barrier.oldLayout=copy.reuse?VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL:VK_IMAGE_LAYOUT_UNDEFINED;
        barrier.newLayout=VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
        barrier.srcQueueFamilyIndex=barrier.dstQueueFamilyIndex=VK_QUEUE_FAMILY_IGNORED;
        barrier.image=copy.image;barrier.subresourceRange={VK_IMAGE_ASPECT_COLOR_BIT,0,copy.levels,0,1};
        textureUploadBarriers.push_back(barrier);reused=reused||copy.reuse;
    }
    const auto count=static_cast<std::uint32_t>(textureUploadBarriers.size());
    vkCmdPipelineBarrier(commands,reused?VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT:VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT,
        VK_PIPELINE_STAGE_TRANSFER_BIT,0,0,nullptr,0,nullptr,count,textureUploadBarriers.data());
    ++statistics.textureUploadBarrierCalls;
    for(const auto& copy:textureCopies)
        vkCmdCopyBufferToImage(commands,copy.buffer,copy.image,VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
            copy.count,textureCopyRegions.data()+copy.first);
    for(auto& barrier:textureUploadBarriers) {
        barrier.srcAccessMask=VK_ACCESS_TRANSFER_WRITE_BIT;barrier.dstAccessMask=VK_ACCESS_SHADER_READ_BIT;
        barrier.oldLayout=VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;barrier.newLayout=VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    }
    vkCmdPipelineBarrier(commands,VK_PIPELINE_STAGE_TRANSFER_BIT,VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT,
        0,0,nullptr,0,nullptr,count,textureUploadBarriers.data());
    ++statistics.textureUploadBarrierCalls;
    if(count>=16) {
        char detail[128]{};std::snprintf(detail,sizeof(detail),"images=%u barrier_calls=2 bytes=%llu",
            count,static_cast<unsigned long long>(statistics.textureUploadBytes));
        platform::RecordSessionEvent("renderer.texture_upload_batch",detail);
    }
    textureCopies.clear();textureCopyRegions.clear();textureUploadBarriers.clear();
}

} // namespace hp2
#endif // HP2_ENABLE_VULKAN
