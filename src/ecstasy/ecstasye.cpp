#include "indep/inc/AICarController.hpp"
#include "indep/inc/Ecstasy.hpp"
#include "inc/EcstasyE.hpp"
#include "indep/inc/Flags.hpp"
#include "indep/inc/NativeRenderSettings.hpp"
#if defined(_M_X64) || defined(__SSE2__)
#include <xmmintrin.h>
#endif

#include "CameraMover.hpp"
#include "indep/inc/RaceCoordinator.hpp"
#include "bware/inc/bWare.hpp"
#include "indep/inc/eLight.hpp"
#include "indep/inc/eEnvMap.hpp"
#include "indep/inc/AcidFX.hpp"
#include "indep/inc/FlailerDB.hpp"
#include "indep/inc/Texture.hpp"
#include "indep/inc/eMath.hpp"
#include "indep/inc/Scenery.hpp"
#include "indep/inc/WorldObject.hpp"
#include "indep/inc/CarInfo.hpp"
#include "indep/inc/Player.hpp"
#include "indep/inc/GameFlow.hpp"
#include "indep/inc/NIS.hpp"
#include "indep/inc/Clans.hpp"
#include "indep/inc/World.hpp"
#include "indep/inc/WeatherMan.hpp"
#include "indep/inc/FMenus.hpp"
#include "indep/inc/Fred.hpp"
#include "indep/inc/Timer.hpp"
#include "bware/inc/bChunk.hpp"
#include "bware/inc/bMath.hpp"
#include <cstring>
#include <algorithm>
#include <cmath>
#include <vector>
#include <unordered_map>
#include <atomic>
#include <exception>
#include <cstdio>
#include <sstream>
#include <iterator>
#include <list>
#include <memory_resource>
#include <type_traits>
#include <filesystem>
#include <fstream>

#if defined(_WIN32)
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#elif defined(__linux__)
#include <sched.h>
#endif

namespace {
const EditorMarkerSolid* findModelSolid(const EditorMarkerResources* root,uint32_t key)
{
    for(const EditorMarkerResources* resource=root;resource;resource=resource->nextCatalogue)
        for(size_t index=0;index<resource->solidCount;++index)
            if(resource->solids[index].key==key)return resource->solids+index;
    return nullptr;
}

EditorMarkerTexture* findModelTexture(EditorMarkerResources* root,uint32_t key)
{
    for(EditorMarkerResources* resource=root;resource;resource=resource->nextCatalogue)
        for(size_t index=0;index<resource->textureCount;++index)
            if(resource->textures[index].key==key)return resource->textures+index;
    return nullptr;
}
}

namespace hp2 {
unsigned NativeSceneEffectiveHardwareConcurrency() noexcept
{
    const unsigned reported=std::max(1u,std::thread::hardware_concurrency());
#if defined(_WIN32)
    DWORD_PTR processMask=0,systemMask=0;
    const bool processKnown=GetProcessAffinityMask(GetCurrentProcess(),&processMask,&systemMask)!=FALSE;
    GROUP_AFFINITY currentThread{};
    const bool threadKnown=GetThreadGroupAffinity(GetCurrentThread(),&currentThread)!=FALSE;
    std::uint64_t affinityMask=processKnown ? static_cast<std::uint64_t>(processMask):0;
    if(threadKnown) {
        const auto threadMask=static_cast<std::uint64_t>(currentThread.Mask);
        affinityMask=affinityMask ? affinityMask&threadMask:threadMask;
    }
    // Windows 11 may expose more than one processor group to a process.
    // GetThreadGroupAffinity describes only its primary group, so an
    // unrestricted primary-group mask must not become an artificial cap.
    // Explicit narrower affinity remains authoritative. Workers are left to
    // the OS scheduler; we never overwrite the user's affinity assignment.
    const bool narrowerProcess=processKnown && processMask && processMask!=systemMask;
    const bool narrowerThread=threadKnown && processKnown && systemMask && currentThread.Mask!=systemMask;
    if(!narrowerProcess && !narrowerThread && GetActiveProcessorGroupCount()>1) {
        try {
            USHORT groupCount=0;
            GetProcessGroupAffinity(GetCurrentProcess(),&groupCount,nullptr);
            if(groupCount>1) {
                std::vector<USHORT> groups(groupCount);
                if(GetProcessGroupAffinity(GetCurrentProcess(),&groupCount,groups.data())) {
                    unsigned available=0;
                    for(USHORT index=0;index<groupCount;++index)
                        available+=GetActiveProcessorCount(groups[index]);
                    if(available)return available;
                }
            }
        } catch(...) {
            // An optional topology allocation cannot break a render frame.
            // The primary affinity mask below remains a valid fallback.
        }
    }
    if(affinityMask) {
        unsigned count=0;
        while(affinityMask) {affinityMask&=affinityMask-1;++count;}
        return count;
    }
#elif defined(__linux__)
    cpu_set_t allowed;
    CPU_ZERO(&allowed);
    if(sched_getaffinity(0,sizeof(allowed),&allowed)==0) {
        const auto count=static_cast<unsigned>(CPU_COUNT(&allowed));
        if(count)return count;
    }
#endif
    // A failed optional affinity query does not make a multicore CPU a
    // single-core machine. The OS still enforces its actual affinity.
    return reported;
}

std::int32_t environmentMappingEnabled=1; // Released writable EnableEnvMap32F720.
std::array<float,2> textureAnimationScrollSpeed{};
std::int32_t textureAnimationScrollMode=1;
float textureAnimationScrollInterval=1.0f;
EcstasyNativeRenderPolicy nativeRenderPolicy;
std::uint32_t ecstasyCaptureNativeRenderEggState() noexcept
{
    return (nativeRenderPolicy.texturing ? EcstasyRenderEggTexturing:0u) |
        (nativeRenderPolicy.wireframe ? EcstasyRenderEggWireframe:0u) |
        (nativeRenderPolicy.pixelClampOverride ? EcstasyRenderEggClampTopLeft:0u);
}
struct ResourceRegistry::Storage {
    EditorMarkerResources& models;
    CarReplayAnimationRegistry& animations;
    ChopperEffectData& effects;
    frontend::FlailerResources& flailer;
    LightTextureResources light;
    SunResources sun;
    LightSceneRegistry lights;
    QueuedFileService* queuedFiles{};
    std::array<EditorMarkerTexture*,9> specialTextures{};
    Storage(EditorMarkerResources& bank,CarReplayAnimationRegistry& animationList,
        ChopperEffectData& effectData,frontend::FlailerResources& ui)
        :models(bank),animations(animationList),effects(effectData),flailer(ui)
    {}
};

ResourceRegistry::ResourceRegistry(EditorMarkerResources& models,CarReplayAnimationRegistry& animations,
    ChopperEffectData& effects,frontend::FlailerResources& flailer)
    :storage_(std::make_unique<Storage>(models,animations,effects,flailer))
{
    Require(!models.catalogueRoot,"Resource registry requires the canonical model bank");
    Require(!models.resourceRegistry,"Model bank already has its actual resource registry");
    models.resourceRegistry=this;
}
ResourceRegistry::~ResourceRegistry()
{
    ecstasyDeleteAllDuplicatedSolids(&storage_->models);
    if (storage_->models.resourceRegistry==this)storage_->models.resourceRegistry=nullptr;
}
EditorMarkerResources& ResourceRegistry::Models() noexcept { return storage_->models; }
CarReplayAnimationRegistry& ResourceRegistry::Animations() noexcept { return storage_->animations; }
ChopperEffectData& ResourceRegistry::Effects() noexcept { return storage_->effects; }
frontend::FlailerResources& ResourceRegistry::Flailer() noexcept { return storage_->flailer; }
SunResources& ResourceRegistry::Sun() noexcept {return storage_->sun;}
LightSceneRegistry& ResourceRegistry::Lights() noexcept {return storage_->lights;}
void ResourceRegistry::BindQueuedFiles(QueuedFileService& files)
{
    Require(!storage_->queuedFiles || storage_->queuedFiles==&files,
        "Resource registry cannot borrow a second queued-file service");
    storage_->queuedFiles=&files;
}
QueuedFileService* ResourceRegistry::QueuedFiles() const noexcept {return storage_->queuedFiles;}
const EditorMarkerTexture* ResourceRegistry::FindTexture(std::uint32_t key) const noexcept
{ return findModelTexture(&storage_->models,key); }
EditorMarkerTexture* ResourceRegistry::ResolveTexture(std::uint32_t key,bool fallback)
{
    if(auto* texture=texturePackRegistry.ResolveLoadedTexture(storage_->models,key))return texture->descriptor;
    // PAL1ABF48(a2=0) uses1AC3F0: pixels and any required palette must
    // already belong to the same record. Metadata alone is not drawable.
    // The separate a2=1 metadata lookup is not requested by these callers.
    return fallback && key!=0x19006835u ? ResolveTexture(0x19006835u,false) : nullptr;
}
const EditorMarkerLightMaterial* ResourceRegistry::FindLightMaterial(std::uint32_t key) const noexcept
{
    for (auto* catalogue=storage_->models.lightMaterialCatalogues;catalogue;catalogue=catalogue->next)
        for (const auto& material:catalogue->materials)if (material.key==key)return &material;
    return storage_->models.defaultLightMaterial;
}
bool ResourceRegistry::IsTextureAlive(const EditorMarkerTexture* texture) const noexcept
{
    if (!texture)return false;
    for (auto* resource=&storage_->models;resource;resource=resource->nextCatalogue)
        for (std::size_t index=0;index<resource->textureCount;++index)
            if (resource->textures+index==texture)return true;
    return false;
}
void ResourceRegistry::ResourceRefresh()
{
    auto& models=storage_->models;
    if (models.fixupsBlocked)return;
    if (models.modelsChanged || models.texturesChanged) {
        if (models.texturesChanged)
            for (auto* catalogue=&models;catalogue;catalogue=catalogue->nextCatalogue)
                for (std::size_t index=0;index<catalogue->solidCount;++index)
                    if (auto* geometry=catalogue->solids[index].geometry) {
                        geometry->FixTextureTable(*this);
                        geometry->FixStripSTs();
                        geometry->CalcAutoK();
                    }
        editorMarkerModelsReconnectAll(&models);
        carReplayAnimationReconnectAll(&storage_->animations);
        RefreshSpecialTextures();
        models.modelsChanged=0;models.texturesChanged=0;
        storage_->animations.reconnectRequired=0;
    }
    carReplayAnimationResourceEndFixup(&storage_->animations);
}
void ResourceRegistry::UpdateLightTextures() { storage_->light.UpdateTextures(*this); }
void ResourceRegistry::RefreshSpecialTextures()
{
    constexpr std::array<std::uint32_t,9> keys{0xdbd4u,0xcf29d0dfu,0x32283a11u,
        0x02c8711cu,0xbad886d4u,0xab9a6e21u,0x0184d1f8u,0xb9ab56e4u,0x4ecc769cu};
    for (std::size_t index=0;index<keys.size();++index)
        storage_->specialTextures[index]=ResolveTexture(keys[index],false);
    auto* descriptor=storage_->specialTextures[7];
    if (!descriptor)return;
    auto* texture=textureInfoForDescriptor(descriptor);
    Require(texture!=nullptr,"Special texture has no canonical pixel/palette owner");
    auto* palette=texture->palette.MutableData();
    if (!palette)return;
    Require(texture->paletteBytes>=0 && texture->palette.size>=static_cast<std::size_t>(texture->paletteBytes),
        "Special texture palette extent is truncated");
    CreateSpecialTexturePalette(palette,static_cast<std::size_t>(texture->paletteBytes)/4u);
}
void ResourceRegistry::CreateSpecialTexturePalette(std::uint8_t* palette,std::size_t count)
{
    Require(palette || !count,"Special palette has no output storage");
    for(std::size_t index=0;index<count;++index) {
        const float angle=static_cast<float>(index)/static_cast<float>(count)*1.5707499980926514f+
            1.5707964897155762f;
        const float intensity=std::max(rotationSineRadians(angle),0.009999999776482582f);
        // PAL103328..103360's float-word conversion preserves an intensity
        // near its input, not int(intensity) reinterpreted as a denormal.
        // Native PC evaluates the curve directly and retains the final byte
        // truncation. In particular intensity1 must produce128, never0.
        const auto lane=static_cast<std::uint8_t>(convertFloatToInt32(std::clamp(intensity*128.0f,0.0f,255.0f)));
        std::fill_n(palette+index*4u,4,lane);
    }
}

const EditorMarkerTexture* ResourceRegistry::LightTexture(std::size_t index) const
{ return storage_->light.At(index); }
void ResourceRegistry::RetireTextureCatalogue(const EditorMarkerResources& catalogue) noexcept
{
    // RefreshSpecialTextures borrows descriptors from their actual pack.
    // During original track/common retirement fixups remain blocked, but the
    // native RAII catalogue is freed immediately. Revoke only its aliases
    // before detaching; no lookup, rebinding, or fallback is performed here.
    for(auto*& texture:storage_->specialTextures)
        for(std::size_t index=0;texture && index<catalogue.textureCount;++index)
            if(texture==catalogue.textures+index)texture=nullptr;
}
const EditorMarkerTexture* ResourceRegistry::RearViewTexture(std::size_t index) const
{
    Require(index<2,"Rear-view special texture index is outside its source pair");
    return storage_->specialTextures[index];
}
const EditorMarkerTexture* ResourceRegistry::SpecialTexture(std::size_t index) const
{
    Require(index<storage_->specialTextures.size(),"Special texture index is outside the original table");
    return storage_->specialTextures[index];
}
}

namespace {
const EditorMarkerTexture& stripTexture(const EditorMarkerSolidGeometry& geometry,
    const EditorMarkerSolidGeometry::Strip& strip)
{
    hp2::Require(strip.textureIndex>=0 && static_cast<std::size_t>(strip.textureIndex)<geometry.textures.size(),
        "Solid strip texture index is outside its retained table");
    const auto* texture=geometry.textures[static_cast<std::size_t>(strip.textureIndex)].texture;
    hp2::Require(texture && texture->authoredRecord && texture->authoredRecordSize>=0x74,
        "Solid texture binding has no actual texture descriptor");
    return *texture;
}

float solidApproximateLog2(float value)
{
    std::uint32_t bits;std::memcpy(&bits,&value,4);
    const int exponent=static_cast<int>((bits>>23)&255u);
    const int power=exponent-127<1 ? exponent-128 : exponent-126;
    const float iterations=std::fabs(finiteRatio(127.0f,static_cast<float>(power)));
    const float factor=value;
    for (int i=1;i<convertFloatToInt32(iterations);++i)value*=factor;
    std::memcpy(&bits,&value,4);
    return finiteRatio(static_cast<float>(static_cast<int>((bits>>23)&255u)-127),iterations);
}

std::int16_t solidTextureK(const EditorMarkerTexture& texture,float ratio)
{
    const auto* record=texture.authoredRecord;
    int bias=hp2::ReadU16(record+0x72)&0xfff;
    if (bias&0x800)bias-=0x1000;
    if (ratio==0.0f)return 0;
    std::int8_t level;std::memcpy(&level,record+0x71,1);
    const std::uint32_t scaleBits=1u<<(static_cast<std::uint32_t>(level)&31u);
    std::int32_t scale;std::memcpy(&scale,&scaleBits,4);
    const float logarithm=solidApproximateLog2(finiteRatio(1.0f,std::sqrt(std::fabs(ratio))));
    const float difference=static_cast<float>(bias)*0.0625f-logarithm*static_cast<float>(scale);
    const auto packed=static_cast<std::uint16_t>(convertFloatToInt32(difference*16.0f));
    std::int16_t result;std::memcpy(&result,&packed,2);return result;
}
}

void EditorMarkerSolidGeometry::FixTextureTable(hp2::ResourceRegistry& resources)
{
    for (auto& binding:textures)binding.texture=resources.ResolveTexture(binding.key,true);
    for(auto& strip:strips)if(strip.pcTrack)for(std::size_t stage=0;stage<4;++stage) {
        const auto key=strip.pcTrack->textureKeys[stage];
        strip.pcTrack->textures[stage]=key?resources.ResolveTexture(key,false):nullptr;
    }
}
void EditorMarkerSolidGeometry::FixLightMaterialTable(hp2::ResourceRegistry& resources)
{
    lightMaterials.resize(lightMaterialKeys.size());
    for (std::size_t index=0;index<lightMaterialKeys.size();++index)
        lightMaterials[index]=resources.FindLightMaterial(lightMaterialKeys[index]);
}

void EditorMarkerSolidGeometry::PrepareNativeCulling()
{
    auto compact=std::make_shared<std::vector<NativeCullStrip>>();
    compact->reserve(strips.size());
    for(const auto& strip:strips)compact->push_back({strip.minimum,strip.maximum,
        strip.cullDirectionXY,strip.autoKProjection,strip.autoKAngle,
        static_cast<std::uint16_t>(strip.flags&0x1000u)});
    nativeCullStrips=std::move(compact);
}

void EditorMarkerSolidGeometry::Strip::PrepareNativeTopology()
{
    if(nativeVertexRevision)StampNativeVertexRevision();
    const std::size_t count=positions.size();
    hp2::Require(count<=48,"Native solid strip topology exceeds source vertex limit");
    nativeUniqueOrder.clear();nativeTriangleOrder.clear();
    nativeUniqueOrder.reserve(count);
    nativeTriangleOrder.reserve(count>2 ? (count-2)*3 : 0);
    std::uint64_t visited=0;
    for(std::size_t triangle=2;triangle<count;++triangle) {
        if(drawDisableMask&(std::uint64_t{1}<<triangle))continue;
        const std::size_t corners[]={triangle-2+(triangle&1u),
            triangle-1-(triangle&1u),triangle};
        for(const auto vertex:corners) {
            const auto bit=std::uint64_t{1}<<vertex;
            if(!(visited&bit)) {
                nativeUniqueOrder.push_back(static_cast<std::uint8_t>(vertex));
                visited|=bit;
            }
            nativeTriangleOrder.push_back(static_cast<std::uint8_t>(vertex));
        }
    }
    nativeTopologyCount=count;
    nativeTopologyMask=drawDisableMask;
}

void EditorMarkerSolidGeometry::Strip::StampNativeVertexRevision() noexcept
{
    static std::atomic<std::uint64_t> nextRevision{};
    nativeVertexRevision=nextRevision.fetch_add(1,std::memory_order_relaxed)+1;
}

namespace {
bool untexturedPcGouraud(const EditorMarkerSolidGeometry::Strip& strip) noexcept
{
    return strip.pcTrack && strip.pcTrack->technique==5 && !strip.pcTrack->textureEnabled;
}
}

void EditorMarkerSolidGeometry::FixStripSTs()
{
    for (auto& strip:strips) {
        if(untexturedPcGouraud(strip))continue;
        const auto& texture=stripTexture(*this,strip);
        if (texture.key==0x19006835u)continue;
        const std::uint16_t dimensions[2]={hp2::ReadU16(texture.authoredRecord+0x24),
            hp2::ReadU16(texture.authoredRecord+0x26)};
        float ratios[2],inverses[2];bool changed[2];
        for (int axis=0;axis<2;++axis) {
            hp2::Require(dimensions[axis]>0 && dimensions[axis]<=32767,"Solid texture dimension is invalid");
            std::uint32_t power=1;while (power<dimensions[axis])power<<=1;
            ratios[axis]=static_cast<float>(dimensions[axis])/static_cast<float>(power);
            const auto scale=static_cast<std::uint16_t>(convertFloatToInt32(ratios[axis]*32768.0f));
            changed[axis]=scale!=strip.textureScales[axis];
            inverses[axis]=finiteRatio(1.0f,static_cast<float>(strip.textureScales[axis])*0.000030517578125f);
        }
        if (!changed[0] && !changed[1])continue;
        if(strip.nativeVertexRevision)strip.StampNativeVertexRevision();
        for (auto& st:strip.textureCoordinates)
            for (int axis=0;axis<2;++axis)if (changed[axis]) {
                st[axis]*=inverses[axis];st[axis]*=ratios[axis];
            }
        for (int axis=0;axis<2;++axis)if (changed[axis])
            strip.textureScales[axis]=static_cast<std::uint16_t>(convertFloatToInt32(ratios[axis]*32768.0f));
    }
}

void EditorMarkerSolidGeometry::CalcAutoK()
{
    for (auto& strip:strips) {
        if(untexturedPcGouraud(strip)){strip.autoK=0;strip.mipLevelScale=0;continue;}
        const auto& texture=stripTexture(*this,strip);
        const float projection=static_cast<float>(strip.autoKProjection)*0.00006103515625f;
        const float perpendicular=std::sqrt(std::fabs(1.0f-projection*projection));
        const float cosine=maximumFinite(0.0f,rotationSineAngle(static_cast<std::uint16_t>(strip.autoKAngle+0x4000u)));
        const float coefficient=(cosine*0.4f+0.6f)*0.8f;
        const float denominator=maximumFinite((coefficient*perpendicular+1.0f)-coefficient,0.001f);
        const int width=static_cast<int>(hp2::ReadU16(texture.authoredRecord+0x24));
        const int height=static_cast<int>(hp2::ReadU16(texture.authoredRecord+0x26));
        strip.autoK=solidTextureK(texture,finiteRatio(strip.autoKScale*static_cast<float>(width*height),denominator));
        strip.mipLevelScale=texture.authoredRecord[0x71];
        // Source SetMipMapK writes the low byte to the strip attribute.
        // Vulkan will consume this CPU value, not an invented GS packet.
    }
}

int32_t editorMarkerResourcesAttach(EditorMarkerResources* root,EditorMarkerResources* catalogue)
{
    if(!root || !catalogue || catalogue->catalogueRoot ||
       catalogue->nextCatalogue || catalogue->first)return 0;
    if(root->catalogueRoot)root=root->catalogueRoot;
    if(root==catalogue)return 0;
    EditorMarkerResources* tail=root;
    while(tail->nextCatalogue)tail=tail->nextCatalogue;
    tail->nextCatalogue=catalogue;
    catalogue->catalogueRoot=root;
    if(catalogue->solidCount)root->modelsChanged=1;
    if(catalogue->textureCount)root->texturesChanged=1;
    ++root->bindingRevision;
    return 1;
}

void editorMarkerResourcesDetach(EditorMarkerResources* catalogue)
{
    if(!catalogue || !catalogue->catalogueRoot)return;
    EditorMarkerResources* root=catalogue->catalogueRoot;
    EditorMarkerResources* previous=root;
    while(previous->nextCatalogue && previous->nextCatalogue!=catalogue)previous=previous->nextCatalogue;
    if(previous->nextCatalogue!=catalogue)return;
    if(root->resourceRegistry)root->resourceRegistry->RetireTextureCatalogue(*catalogue);
    previous->nextCatalogue=catalogue->nextCatalogue;
    catalogue->nextCatalogue=nullptr;
    catalogue->catalogueRoot=nullptr;
    if(catalogue->solidCount)root->modelsChanged=1;
    if(catalogue->textureCount)root->texturesChanged=1;
    ++root->bindingRevision;
}

void editorMarkerModelInitialize(EditorMarkerModel* model,EditorMarkerResources* resources,uint32_t key)
{
    std::memset(model,0,sizeof(*model));
    if(resources->catalogueRoot)resources=resources->catalogueRoot;
    model->resources=resources;
    model->key=key;
    if(!key)return;
    editorMarkerModelReconnectSolid(model);
    model->previous=resources->last;
    if(resources->last)resources->last->next=model;
    else resources->first=model;
    resources->last=model;
}

void editorMarkerModelSetReplacement(EditorMarkerModel* model,EditorMarkerReplacement* replacement)
{
    // The two-argument native caller still requires the complete original
    // attach contract: publish replacements, apply bindings and repair STs.
    // Reconnecting the table alone leaves source geometry using old UVs.
    ++model->resources->bindingRevision;
    editorMarkerModelAttachReplacementTextures(model,replacement,replacement ? 1:0,
        model->detailLevel);
}

void editorMarkerModelAttachReplacementTextures(EditorMarkerModel* model,
    EditorMarkerReplacement* replacements,int32_t count,int32_t detailLevel)
{
    // PAL10C798. These are the original shared replacement cells. Each model
    // records its own detail index into them; geometry remains in its eSolid.
    model->replacement=replacements;
    const auto countByte=static_cast<std::uint8_t>(count);
    const auto detailByte=static_cast<std::uint8_t>(detailLevel);
    std::memcpy(&model->replacementCount,&countByte,1);
    std::memcpy(&model->detailLevel,&detailByte,1);
    editorMarkerModelReconnectTextureTable(model);
    if (model->solid) {
        editorMarkerModelApplyReplacementTextureTable(model);
        hp2::Require(model->solid->geometry!=nullptr,"Model has no decoded geometry owner");
        model->solid->geometry->FixStripSTs();
    }
}

int32_t editorMarkerModelRenameTexture(EditorMarkerModel* model,uint32_t originalKey,uint32_t replacementKey)
{
    // PAL10C7F0 changes the first matching key in the live solid table.
    if (!model->solid)return 0;
    hp2::Require(model->solid->geometry && model->resources && model->resources->resourceRegistry,
        "Model texture rename has no geometry/resource owner");
    for (auto& texture:model->solid->geometry->textures)if (texture.key==originalKey) {
        texture.key=replacementKey;
        texture.texture=model->resources->resourceRegistry->ResolveTexture(replacementKey,true);
        return 1;
    }
    return 0;
}

void editorMarkerSolidReplaceLightMaterial(const EditorMarkerSolid* solid,uint32_t originalKey,
    const EditorMarkerLightMaterial* replacement)
{
    // PAL10C4B0 replaces every matching material pointer, retaining the keys.
    hp2::Require(solid && solid->geometry,"Light material replacement has no solid geometry");
    auto& geometry=*solid->geometry;
    hp2::Require(geometry.lightMaterials.size()==geometry.lightMaterialKeys.size(),
        "Light material keys and references differ");
    for (std::size_t index=0;index<geometry.lightMaterialKeys.size();++index)
        if (geometry.lightMaterialKeys[index]==originalKey)geometry.lightMaterials[index]=replacement;
}

void editorMarkerSolidReplaceLightMaterialKey(const EditorMarkerSolid* solid,EditorMarkerResources* resources,
    uint32_t originalKey,uint32_t replacementKey)
{
    // PAL10C4E0 resolves the same global material catalogue used by the solid.
    hp2::Require(resources && resources->resourceRegistry,"Light material replacement has no registry");
    editorMarkerSolidReplaceLightMaterial(solid,originalKey,
        resources->resourceRegistry->FindLightMaterial(replacementKey));
}

void editorMarkerModelReplaceLightMaterial(EditorMarkerModel* model,uint32_t originalKey,uint32_t replacementKey)
{
    // PAL10CAC0 is the model-to-solid tail call, with the source null test.
    if (model->solid)editorMarkerSolidReplaceLightMaterialKey(
        model->solid,model->resources,originalKey,replacementKey);
}

const EditorMarkerAnimationTree* editorMarkerModelAnimationTree(const EditorMarkerModel* model)
{
    // Complete PAL10CA80: an existing solid owns a tree even when count is0.
    return model->solid ? &model->solid->animationTree : nullptr;
}

void editorMarkerModelReconnectSolid(EditorMarkerModel* model)
{
    if (!model->key)return;
    const auto* solid=findModelSolid(model->resources,model->key);
    if (solid==model->solid)return;
    model->solid=solid;
    model->rigidAnimationStart=0;
    if (!solid || !solid->rigidAnimation || solid->rigidAnimation->playbackType!=0)return;
    model->rigidAnimationStart=0xc000u;
    if (solid->resourceFlags&0x20u)
        model->rigidAnimationStart=static_cast<std::uint16_t>(model->rigidAnimationStart|vectorDefaultRandomBounded(256));
}

void editorMarkerModelReconnectTextureTable(EditorMarkerModel* model)
{
    if (model->replacementCount<=0)return;
    hp2::Require(model->replacement && model->detailLevel>=0 && model->detailLevel<16,
        "Model replacement array or detail level is invalid");
    auto* registry=model->resources->resourceRegistry;
    hp2::Require(registry!=nullptr,"Model replacement requires its actual resource registry");
    for (std::int32_t index=0;index<model->replacementCount;++index) {
        auto& replacement=model->replacement[index];
        replacement.texture=registry->ResolveTexture(replacement.replacementKey,true);
        auto& mapped=replacement.textureIndices[model->detailLevel];mapped=-1;
        if (model->solid && model->solid->geometry) {
            const auto& textures=model->solid->geometry->textures;
            for (std::size_t texture=0;texture<textures.size();++texture)
                if (textures[texture].key==replacement.originalKey) {
                    const auto textureByte=static_cast<std::uint8_t>(texture);
                    std::memcpy(&mapped,&textureByte,1);break;
                }
        }
    }
    editorMarkerModelApplyReplacementTextureTable(model);
}

void editorMarkerModelApplyReplacementTextureTable(EditorMarkerModel* model)
{
    // Actual10C878 is also called by RenderStrips. It changes the shared
    // solid texture table, rather than constructing a per-model copy.
    if (!model->solid || model->replacementCount<=0)return;
    hp2::Require(model->solid->geometry && model->replacement &&
        model->detailLevel>=0 && model->detailLevel<16,
        "Replacement application has an invalid geometry, array or detail binding");
    auto& bindings=model->solid->geometry->textures;
    for (std::int32_t index=0;index<model->replacementCount;++index) {
        const auto& replacement=model->replacement[index];
        const auto mapped=replacement.textureIndices[model->detailLevel];
        if (mapped>=0) {
            hp2::Require(static_cast<std::size_t>(mapped)<bindings.size(),
                "Model replacement binding is outside the solid");
            bindings[static_cast<std::size_t>(mapped)].texture=replacement.texture;
        }
    }
}

void editorMarkerModelsReconnectAll(EditorMarkerResources* resources)
{
    for (auto* model=resources->first;model;model=model->next) {
        editorMarkerModelReconnectSolid(model);
        editorMarkerModelReconnectTextureTable(model);
        if (model->solid && model->solid->geometry)model->solid->geometry->FixStripSTs();
    }
}

void editorMarkerModelDispose(EditorMarkerModel* model)
{
    if(!model->key)return;
    EditorMarkerResources* resources=model->resources;
    if(model->previous)model->previous->next=model->next;
    else resources->first=model->next;
    if(model->next)model->next->previous=model->previous;
    else resources->last=model->previous;
    model->solid=nullptr;
    model->key=0;
    model->replacement=nullptr;
    model->replacementCount=0;
    model->rigidAnimationStart=0;
    model->next=model->previous=nullptr;
}

struct EditorMarkerDuplicatedSolid {
    EditorMarkerSolid solid{};
    std::unique_ptr<EditorMarkerSolidGeometry> geometry;
    EditorMarkerResources catalogue{};
    EditorMarkerDuplicatedSolid* next{};
};

void ecstasySolidChangeName(EditorMarkerSolid* solid,const char* name)
{
    const auto size=std::strlen(name);
    hp2::Require(size<sizeof(solid->name),"Duplicated solid name exceeds its original field");
    std::memcpy(solid->name,name,size+1);
    solid->key=hashString(name);
}

void ecstasyDuplicateSolid(EditorMarkerResources* resources,const char* sourceName,const char* newName)
{
    if (resources->catalogueRoot)resources=resources->catalogueRoot;
    const auto* source=findModelSolid(resources,hashString(sourceName));
    if (!source)return;
    auto copy=std::make_unique<EditorMarkerDuplicatedSolid>();
    copy->solid=*source;
    hp2::Require(source->geometry!=nullptr,"Duplicated solid has no decoded vertex owner");
    copy->geometry=std::make_unique<EditorMarkerSolidGeometry>(*source->geometry);
    copy->solid.geometry=copy->geometry.get();
    copy->solid.resourceFlags=static_cast<std::uint16_t>(copy->solid.resourceFlags|4u);
    ecstasySolidChangeName(&copy->solid,newName);
    copy->catalogue.solids=&copy->solid;
    copy->catalogue.solidCount=1;
    hp2::Require(editorMarkerResourcesAttach(resources,&copy->catalogue)!=0,
        "Duplicated solid could not join its existing resource bank");
    auto** last=&resources->duplicatedSolids;
    while (*last)last=&(*last)->next;
    *last=copy.release();
}

void ecstasyDeleteAllDuplicatedSolids(EditorMarkerResources* resources)
{
    if (resources->catalogueRoot)resources=resources->catalogueRoot;
    auto* copy=resources->duplicatedSolids;
    while (copy) {
        auto* next=copy->next;
        editorMarkerResourcesDetach(&copy->catalogue);
        // Native references must not retain a freed solid. The same live
        // eModel list is used; reconnection selects the surviving catalogue.
        for (auto* model=resources->first;model;model=model->next)
            if (model->solid==&copy->solid)editorMarkerModelReconnectSolid(model);
        delete copy;
        copy=next;
    }
    resources->duplicatedSolids=nullptr;
}

int32_t ecstasyModelNumVertices(const EditorMarkerModel* model)
{
    if (!model->solid)return 0;
    hp2::Require(model->solid->geometry!=nullptr,"Model has no decoded solid geometry");
    return model->solid->geometry->vertexCount;
}

void ecstasySolidSetEnvironmentMapping(const EditorMarkerSolid* solid,uint32_t textureKey,int32_t enabled)
{
    hp2::Require(solid->geometry!=nullptr,"Environment mapping has no decoded solid");
    auto& geometry=*solid->geometry;
    for (auto& strip:geometry.strips) {
        if(untexturedPcGouraud(strip))continue;
        hp2::Require(strip.textureIndex>=0 && static_cast<std::size_t>(strip.textureIndex)<geometry.textures.size(),
            "Environment-mapped strip has an invalid texture selector");
        if (geometry.textures[static_cast<std::size_t>(strip.textureIndex)].key!=textureKey)continue;
        if (enabled)strip.flags=static_cast<std::uint16_t>(strip.flags|0x0100u);
        else strip.flags=static_cast<std::uint16_t>(strip.flags&0xfeffu);
    }
}

void ecstasyModelSetEnvironmentMapping(EditorMarkerModel* model,uint32_t textureKey,int32_t enabled)
{
    if (model->solid)ecstasySolidSetEnvironmentMapping(model->solid,textureKey,enabled);
}

void ecstasyCallDamageVertexFunction(EditorMarkerModel* model,BodyDamageModel* damage,
    EcstasyDamageVertexFunction function)
{
    if (!model->solid)return;
    hp2::Require(model->solid->geometry!=nullptr,"Damage traversal has no live solid geometry");
    std::int32_t vertexIndex=0;
    for (auto& strip:model->solid->geometry->strips) {
        const auto damageFlag=static_cast<std::int32_t>(strip.flags&0x0800u);
        hp2::Require(strip.colors.size()==strip.positions.size(),
            "Damage traversal requires the original RGB555 channel for every vertex");
        if(strip.nativeVertexRevision)strip.StampNativeVertexRevision();
        std::int32_t damaged=0;
        for (std::size_t vertex=0;vertex<strip.positions.size();++vertex) {
            // PAL unpacks XYZ, calls the real function, then packs XYZ back.
            // The native decoded arrays are already its canonical storage.
            auto position=strip.positions[vertex];
            damaged|=function(damage,vertexIndex++,position.data(),&strip.colors[vertex],nullptr,damageFlag);
            strip.positions[vertex]=position;
        }
        if (damageFlag) {
            if (damaged)strip.flags=static_cast<std::uint16_t>(strip.flags&0xfbffu);
            else strip.flags=static_cast<std::uint16_t>(strip.flags|0x0400u);
        }
    }
}

int32_t carCinematicCurrentViewMode(const CarCinematicServices* services)
{
    return services->presentationLayout;
}

void ecstasyViewInitialize(CarCinematicScreen* screen)
{
    std::memset(screen,0,sizeof(*screen));
    screen->viewScale=1.0f;
}

void ecstasyViewsBind(CarCinematicServices* services,CarCinematicView cameras[4],
    EcstasyRenderTarget targets[8])
{
    auto& first=services->screens[0];
    first.id=0;first.target=&targets[0];first.auxiliaryTarget=&targets[3];
    first.enabled=1;first.view=&cameras[0];
    auto& playerOne=services->screens[1];
    playerOne.id=1;playerOne.target=&targets[1];playerOne.auxiliaryTarget=&targets[4];
    playerOne.view=&cameras[1];
    auto& playerTwo=services->screens[2];
    playerTwo.id=2;playerTwo.target=&targets[2];playerTwo.auxiliaryTarget=&targets[5];
    playerTwo.view=&cameras[2];
    auto& mirror=services->screens[3];
    mirror.id=3;mirror.target=&targets[7];mirror.view=&cameras[3];
}

CarCinematicScreen* ecstasyViewAt(CarCinematicServices* services,int32_t index)
{
    // The original bank has ten records. Reject an invalid native binding
    // instead of forming an out-of-range host pointer.
    return index>=0 && index<10 ? services->screens+index : nullptr;
}

CarCinematicScreen* ecstasyViewCurrent(const CarCinematicServices* services)
{
    return services->currentScreen;
}

void ecstasyViewSetCurrent(CarCinematicServices* services,CarCinematicScreen* screen)
{
    services->currentScreen=screen;
}

CarCinematicView* ecstasyViewCurrentCamera(const CarCinematicServices* services)
{
    return services->currentScreen ? services->currentScreen->view : nullptr;
}

void ecstasyViewsUpdateMode(CarCinematicServices* services)
{
    const bool one=services->screens[1].last!=nullptr;
    const bool two=services->screens[2].last!=nullptr;
    const bool mirror=services->screens[3].last!=nullptr;
    services->presentationLayout=one && two ? 3 : one && mirror ? 2 : one ? 1 : 0;
}

void ecstasyViewsApplyMode(CarCinematicServices* services)
{
    // Complete layout switch of PAL107DB0..108048, reached by the actual
    // eDisplayFrame1128F4. GPU retirement is guaranteed by the synchronous
    // native presenter before this next-frame viewport mutation.
    hp2::Require(services && services->screens[0].target,
        "View layout has no actual presentation extent");
    services->appliedPresentationLayout=services->presentationLayoutOverride ?
        services->presentationLayoutOverride:services->presentationLayout;
    auto& one=services->screens[1];auto& two=services->screens[2];auto& mirror=services->screens[3];
    hp2::Require(one.target && two.target && mirror.target,"Original view target bank is incomplete");
    auto& first=*one.target;auto& second=*two.target;auto& rear=*mirror.target;
    auto& firstAux=one.auxiliaryTarget ? *one.auxiliaryTarget:first;
    auto& secondAux=two.auxiliaryTarget ? *two.auxiliaryTarget:second;
    const auto width=services->screens[0].target->width,height=services->screens[0].target->height;
    const auto rectangle=[](EcstasyRenderTarget& target,int32_t left,int32_t top,int32_t w,int32_t h) {
        target.left=left;target.top=top;target.width=w;target.height=h;
    };
    switch(services->appliedPresentationLayout) {
    case 3:
        rectangle(first,0,0,width,height/2);rectangle(second,0,height/2,width,height/2);
        rectangle(firstAux,0,0,width,height/2);rectangle(secondAux,0,height/2,width,height/2);
        rectangle(rear,0,0,0,0);first.enabled=second.enabled=1;one.enabled=two.enabled=1;
        rear.enabled=0;mirror.enabled=0;break;
    case 4:
        rectangle(first,0,0,width/2,height);rectangle(second,width/2,0,width/2,height);
        rectangle(firstAux,0,0,width/2,height);rectangle(secondAux,width/2,0,width/2,height);
        rectangle(rear,0,0,0,0);first.enabled=second.enabled=1;one.enabled=two.enabled=1;
        rear.enabled=0;mirror.enabled=0;break;
    case 2:
        rectangle(first,0,0,width,height);rectangle(second,0,0,0,0);
        rectangle(firstAux,0,0,width,height);rectangle(secondAux,0,0,0,0);
        rectangle(rear,0,0,256,64);first.enabled=1;one.enabled=1;
        second.enabled=0;two.enabled=0;rear.enabled=1;mirror.enabled=1;break;
    case 0:case 1:
        rectangle(first,0,0,width,height);rectangle(second,0,0,0,0);
        rectangle(firstAux,0,0,width,height);rectangle(secondAux,0,0,0,0);
        rectangle(rear,0,0,0,0);first.enabled=1;one.enabled=1;
        second.enabled=0;two.enabled=0;rear.enabled=0;mirror.enabled=0;break;
    default:break; // Source unsigned mode>=5 returns without layout writes.
    }
}

void ecstasyViewAttachCameraMover(CarCinematicServices* services,
    CarCinematicScreen* screen,CarCinematicBase* camera)
{
    camera->previous=screen->last;camera->next=nullptr;
    if (screen->last)screen->last->next=camera;else screen->first=camera;
    screen->last=camera;
    ecstasyViewsUpdateMode(services);
}

void ecstasyViewDetachCameraMover(CarCinematicServices* services,
    CarCinematicScreen* screen,CarCinematicBase* camera)
{
    if (camera->previous)camera->previous->next=camera->next;else screen->first=camera->next;
    if (camera->next)camera->next->previous=camera->previous;else screen->last=camera->previous;
    // Source unlink does not clear the removed node's own links.
    ecstasyViewsUpdateMode(services);
}

void ecstasyViewLocalToScreenClip(const CarCinematicScreen* screen,float output[16],
    const float localToWorld[16])
{
    eMulMatrix(output,localToWorld,screen->matrices.worldToScreenClip);
}

void ecstasyViewLocalToClip(const CarCinematicScreen* screen,float output[16],
    const float localToWorld[16])
{
    eMulMatrix(output,localToWorld,screen->matrices.worldToClip);
}

void ecstasyViewBiasMatrixForZSorting(const CarCinematicScreen* screen,
    float matrix[16],float scale)
{
    if (!screen->view)return;
    float adjustment[16];eIdentity(adjustment);
    const auto& eye=screen->view->current.eye;
    for (int axis=0;axis<4;++axis)
        adjustment[12+axis]=(matrix[12+axis]-eye[axis])*scale+eye[axis];
    adjustment[0]=adjustment[5]=adjustment[10]=scale;adjustment[15]=1.0f;
    matrix[12]=matrix[13]=matrix[14]=0.0f;matrix[15]=1.0f;
    eMulMatrix(matrix,matrix,adjustment);
}

int32_t ecstasyViewPixelSize(const CarCinematicScreen* screen,float size,float distance)
{
    const float result=size*0.5f<distance ? size*screen->pixelScale/distance :
        screen->pixelScale+screen->pixelScale;
    return convertFloatToInt32(result);
}

namespace {
int32_t viewPositionPixelsAtScale(const CarCinematicScreen* screen,
    const float position[3],float radius,float pixelScale)
{
    const auto& camera=screen->view->current;
    const float x=position[0]-camera.eye[0],y=position[1]-camera.eye[1],z=position[2]-camera.eye[2];
    float facing=x*camera.forward[0]+y*camera.forward[1];
    facing=facing+z*camera.forward[2];
    if (facing < -radius)return 0;
    const float distance=std::sqrt((x*x+y*y)+z*z)-radius;
    const float result=radius*0.5f<distance ? radius*pixelScale/distance : pixelScale+pixelScale;
    return convertFloatToInt32(result);
}
}

int32_t ecstasyViewPositionPixelSize(const CarCinematicScreen* screen,
    const float position[3],float radius)
{
    // A discarded source ticker read has no native rendering side effect.
    // Do not issue QueryPerformanceCounter once per object per camera.
    return viewPositionPixelsAtScale(screen,position,radius,screen->pixelScale);
}

int32_t ecstasyViewSourcePositionPixelSize(const CarCinematicScreen* screen,
    const float position[3],float radius)
{
    hp2::Require(screen && screen->view && screen->matricesCalculated &&
        std::isfinite(screen->sourcePixelScale) && screen->sourcePixelScale>0.0f,
        "Authored projected size requires the calculated source focal scale");
    return viewPositionPixelsAtScale(screen,position,radius,screen->sourcePixelScale);
}

int32_t ecstasyViewNativePositionPixelSize(const CarCinematicScreen* screen,
    const float position[3],float radius,int32_t sourceFocal)
{
    hp2::Require(screen && screen->view && screen->matricesCalculated,
        "Native visibility requires a calculated view");
    const float focal=sourceFocal ? screen->sourcePixelScale:screen->pixelScale;
    return viewPositionPixelsAtScale(screen,position,radius,
        focal*hp2::nativeViewDistanceScale(screen->id));
}

int32_t ecstasyViewBoundsPixelSize(const CarCinematicScreen* screen,
    const float first[3],const float second[3])
{
    const float dx=first[0]-second[0],dy=first[1]-second[1],dz=first[2]-second[2];
    const float radius=std::sqrt((dx*dx+dy*dy)+dz*dz)*0.5f;
    const auto& camera=screen->view->current;
    const float x=(first[0]+second[0])*0.5f-camera.eye[0];
    const float y=(first[1]+second[1])*0.5f-camera.eye[1];
    const float z=(first[2]+second[2])*0.5f-camera.eye[2];
    float facing=x*camera.forward[0]+y*camera.forward[1];facing=facing+z*camera.forward[2];
    if (facing < -radius)return 0;
    const float distance=std::sqrt((x*x+y*y)+z*z)-radius;
    // This overload uses radius, rather than radius/2, in the near test.
    float result=screen->pixelScale;
    if (radius<distance)result=radius*result/distance;
    return convertFloatToInt32(result);
}

void ecstasyViewScreenPosition(const CarCinematicScreen* screen,float output[3],
    const float position[3])
{
    const float point[4]={position[0],position[1],position[2],1.0f};
    float transformed[4];eRotTransPers(transformed,screen->matrices.worldToScreen,point);
    const auto* target=screen->target;
    output[2]=transformed[2];
    output[0]=transformed[0]+static_cast<float>(target->width/2);
    output[1]=transformed[1]+static_cast<float>(target->height/2);
}

float ecstasyViewScreenWidth(const CarCinematicScreen* screen)
{
    return static_cast<float>(screen->target->width);
}

float ecstasyViewScreenHeight(const CarCinematicScreen* screen)
{
    return static_cast<float>(screen->target->height);
}

const char* ecstasyViewIdName(int32_t id)
{
    static const char* const names[]={"EVIEW_FLAILER","EVIEW_PLAYER1","EVIEW_PLAYER2",
        "EVIEW_PLAYER1_RVM","EVIEW_ENVMAP0F","EVIEW_ENVMAP0R","EVIEW_ENVMAP0B",
        "EVIEW_ENVMAP0L","EVIEW_ENVMAP0U","EVIEW_ENVMAP0D"};
    if (id==-1)return "EVIEW_NONE";
    return id>=0 && id<10 ? names[id] : "EVIEW_UNKNOWN(?)";
}

void ecstasyViewProjectionInitialize(EcstasyViewProjectionSettings* settings,
    int32_t horizontalResolution)
{
    settings->referenceFieldOfView=16384;settings->splitFieldOfView=9102;
    settings->horizontalResolution=horizontalResolution;
    settings->horizontalClipScale=0.5f;settings->verticalClipScale=0.5f;
    // Native projection uses centre-relative pixels; the GS raster-origin
    // bias is neither part of an asset nor needed by a PC rasterizer.
    settings->horizontalClipOffset=0.0f;settings->verticalClipOffset=0.0f;
    settings->nativeAspectCorrection=0;settings->nativeSourceVideoMode=0;
    // Released projection endpoint values, converted once from their source
    // representation into ordinary numeric depth units. PC rendering uses
    // these values directly and retains D32 interpolation precision.
    const float ranges[2][6]={{1.0f,65280.0f,4.0f,65535.0f,255.0f,65535.0f},
        {1.0f,524288.0f,4.0f,524800.0f,589824.0f,983040.0f}};
    for(std::size_t row=0;row<2;++row)std::copy_n(ranges[row],6,settings->depthRanges[row]);
}

namespace {
float halfAngleTangent(uint16_t fieldOfView)
{
    const auto half=static_cast<uint16_t>(fieldOfView>>1);
    return rotationSineAngle(half)/vectorCosineAngle(half);
}

void packProjection(EcstasyProjectionPair& output,const float matrix[16])
{
    float inverse[16];afxMatrixInverse(inverse,matrix);
    for (int axis=0;axis<3;++axis) {
        output.diagonal[axis]=matrix[axis*5];
        output.inverseDiagonal[axis]=inverse[axis*5];
    }
    for (int axis=0;axis<4;++axis) {
        output.translation[axis]=matrix[12+axis];
        output.inverseTranslation[axis]=inverse[12+axis];
    }
}

void updateTargetContexts(EcstasyRenderTarget& target,const EcstasyViewMatrices& matrices)
{
    const EcstasyProjectionPair* projections[]={&matrices.screenProjection,&matrices.nearProjection,
        &matrices.frustumProjection};
    target.viewMatrices=&matrices;
    for (int index=0;index<3;++index) {
        auto& context=target.contexts[index];
        std::memcpy(context.worldToClip,matrices.worldToClip,sizeof(context.worldToClip));
        context.projection=*projections[index];
        eTransposeMatrix(context.transposedWorldToView,matrices.worldToView);
    }
}
}

CarCinematicResult ecstasyViewCalculateMatrices(CarCinematicServices* services,
    CarCinematicScreen* screen,float nearOverride,float farOverride,float clipFarOverride)
{
    if (!services || !screen || !screen->view || !screen->target ||
        services->projection.horizontalResolution<=0)return CAR_CINEMATIC_INVALID_BINDING;
    const auto& settings=services->projection;
    const auto& camera=screen->view->current;
    auto& target=*screen->target;
    float nearPlane=camera.nearClip,farPlane=camera.farClip;
    float ratio=halfAngleTangent(settings.referenceFieldOfView)/halfAngleTangent(camera.fieldOfView);
    target.fieldOfViewScale=ratio;
    if (screen->auxiliaryTarget)screen->auxiliaryTarget->fieldOfViewScale=ratio;
    // Source GetFirst is the tail of the native oldest-to-newest stack.
    const auto* first=screen->last;
    const bool exempt=first && (first->kind==1 || first->kind==5);
    if ((screen->id==1 || screen->id==2) && !exempt) {
        const float span=farPlane-nearPlane;
        ratio=halfAngleTangent(settings.splitFieldOfView)/halfAngleTangent(camera.fieldOfView);
        nearPlane=nearPlane*ratio;farPlane=nearPlane+span;
    }
    if (nearOverride!=0.0f)nearPlane=nearOverride;
    if (farOverride!=0.0f)farPlane=farOverride;
    // Extend the actual world/mirror frustum, not the physical Camera or its
    // simulation state. Sky overrides and cubemap cameras keep their ranges.
    if(nearOverride==0.0f && farOverride==0.0f)
        farPlane*=hp2::nativeViewDistanceScale(screen->id);
    screen->nearClip=nearPlane;screen->farClip=farPlane;
    const float tangent=halfAngleTangent(camera.fieldOfView);
    screen->pixelScale=tangent!=0.0f ? static_cast<float>(settings.horizontalResolution/2)/tangent : 10.0f;
    screen->sourcePixelScale=screen->pixelScale;
    screen->fieldOfViewDegrees=static_cast<float>(camera.fieldOfView)*0.0054931640625f;
    float rasterScaleX=target.horizontalScale,rasterScaleY=target.verticalScale;
    const bool nativeProjection=settings.nativeAspectCorrection!=0 && screen->id>0;
    if(nativeProjection && tangent!=0.0f) {
        screen->sourcePixelScale=256.0f/tangent;
        // PAL103124..10316C publishes a512-wide source display. Its
        // SetScreenBuffers1064C8 uses a distinct TV-pixel vertical scale:
        // PAL1.285/512 high, NTSC1.0714286566/448 high. Preserve that
        // vertical framing on square PC pixels and reveal additional world
        // horizontally, instead of cropping it as the window gets wider.
        // Camera eye, authored FOV, chase distance and gameplay stay intact.
        if(screen->id==1 || screen->id==2) {
            const bool ntsc=settings.nativeSourceVideoMode==1;
            const float sourceHeight=ntsc?448.0f:512.0f;
            const float sourceScale=ntsc?1.071428656578064f:1.284999966621399f;
            screen->pixelScale=((256.0f/tangent)*sourceScale)*static_cast<float>(target.height)/sourceHeight;
            rasterScaleX=rasterScaleY=1.0f;
            // The source directional-strip shortcut must not reject the
            // additional horizontal field exposed by a widescreen display.
            const float effective=2.0f*std::atan(static_cast<float>(target.width)/(2.0f*screen->pixelScale))*57.29577951308232f;
            screen->fieldOfViewDegrees=std::max(screen->fieldOfViewDegrees,effective);
        } else {
            // Original256x64 mirror and64-square cubemap targets do not
            // grow with the PC window. Their source focal input stays512.
            screen->pixelScale=256.0f/tangent;
            rasterScaleX=screen->id==3?1.5f:1.0f;
            rasterScaleY=screen->id==3?1.0800000429153442f:1.0f;
        }
    }
    std::memcpy(screen->forward,camera.forward,sizeof(screen->forward));
    const float inversePixel=1.0f/screen->pixelScale;
    const auto* range=settings.depthRanges[target.format==0x31 ? 1 : 0];
    const float span=farPlane-nearPlane,product=farPlane*nearPlane;
    const float depthSlope=((farPlane*range[0]+(-range[1])*nearPlane)/span)/screen->pixelScale;
    const float depthOffset=(product*(range[1]-range[0])/span)/screen->pixelScale;
    const float horizontalSlope=((farPlane*range[2]+(-range[3])*nearPlane)/span)/screen->pixelScale;
    const float horizontalOffset=(product*(range[3]-range[2])/span)/screen->pixelScale;
    const float verticalSlope=((farPlane*range[4]+(-range[5])*nearPlane)/span)/screen->pixelScale;
    const float verticalOffset=(product*(range[5]-range[4])/span)/screen->pixelScale;
    const float xOffset=settings.horizontalClipOffset/screen->pixelScale;
    const float yOffset=settings.verticalClipOffset/screen->pixelScale;
    float screenProjection[16]={rasterScaleX,0,0,0,0,rasterScaleY,0,0,
        xOffset,yOffset,depthSlope,inversePixel,0,0,depthOffset,0};
    float nearProjection[16];std::memcpy(nearProjection,screenProjection,sizeof(nearProjection));
    nearProjection[10]=horizontalSlope;nearProjection[14]=horizontalOffset;
    float frustumProjection[16];std::memcpy(frustumProjection,screenProjection,sizeof(frustumProjection));
    frustumProjection[10]=verticalSlope;frustumProjection[14]=verticalOffset;
    const float width=static_cast<float>(target.width),height=static_cast<float>(target.height);
    const float xClip=width*settings.horizontalClipScale,yClip=height*settings.verticalClipScale;
    float xExtent=width*0.5f,yExtent=height*0.5f;
    if (xClip<xExtent)xExtent=xClip;
    if (yClip<yExtent)yExtent=yClip;
    const float nativeScaleX=nativeProjection?rasterScaleX:1.0f;
    const float nativeScaleY=nativeProjection?rasterScaleY:1.0f;
    const float nearX=(nearPlane*xClip)/(screen->pixelScale*nativeScaleX);
    const float nearY=(nearPlane*yClip)/(screen->pixelScale*nativeScaleY);
    float clip[16];eIdentity(clip);
    clip[0]=(nearPlane+nearPlane)/(nearX+nearX);
    clip[5]=(nearPlane+nearPlane)/(nearY+nearY);
    clip[10]=(farPlane+nearPlane)/span;clip[11]=1.0f;
    clip[14]=(product*-2.0f)/span;clip[15]=0.0f;
    float inverse[16];eIdentity(inverse);
    inverse[0]=1.0f/clip[0];inverse[5]=1.0f/clip[5];
    inverse[10]=0.0f;inverse[11]=1.0f/clip[14];
    inverse[14]=1.0f;inverse[15]=(-clip[10])/clip[14];
    float clipToScreen[16],clipToNear[16],clipToFrustum[16];
    eMulMatrix(clipToScreen,inverse,screenProjection);
    eMulMatrix(clipToNear,inverse,nearProjection);
    eMulMatrix(clipToFrustum,inverse,frustumProjection);
    float screenClip[16];eIdentity(screenClip);
    const float clipFar=clipFarOverride!=0.0f ? clipFarOverride : farPlane;
    const float clipX=nearPlane*xExtent/(screen->pixelScale*nativeScaleX);
    const float clipY=nearPlane*yExtent/(screen->pixelScale*nativeScaleY);
    screenClip[0]=(nearPlane+nearPlane)/(clipX+clipX);
    screenClip[5]=(nearPlane+nearPlane)/(clipY+clipY);
    screenClip[10]=(clipFar+nearPlane)/(clipFar-nearPlane);screenClip[11]=1.0f;
    screenClip[14]=((clipFar*nearPlane)*-2.0f)/(clipFar-nearPlane);screenClip[15]=0.0f;
    // Final10EBF4 multiplication is observable in its float rounding.
    eMulMatrix(screenProjection,clip,clipToScreen);
    auto& matrices=screen->matrices;
    std::memcpy(matrices.worldToView,camera.matrix,sizeof(matrices.worldToView));
    std::memcpy(matrices.clipToScreen,clipToScreen,sizeof(matrices.clipToScreen));
    eMulMatrix(matrices.worldToClip,matrices.worldToView,clip);
    eMulMatrix(matrices.worldToScreen,matrices.worldToView,screenProjection);
    eMulMatrix(matrices.worldToScreenClip,matrices.worldToView,screenClip);
    packProjection(matrices.screenProjection,clipToScreen);
    packProjection(matrices.nearProjection,clipToNear);
    packProjection(matrices.frustumProjection,clipToFrustum);
    updateTargetContexts(target,matrices);
    if (screen->auxiliaryTarget)updateTargetContexts(*screen->auxiliaryTarget,matrices);
    screen->matricesCalculated=1;
    return CAR_CINEMATIC_OK;
}

uint32_t hashBytes(const void* bytes, size_t length)
{
    const uint8_t* source = (const uint8_t*)bytes;
    uint32_t value = UINT32_MAX;
    for (size_t i = 0; i < length; ++i)
        value = value * 33u + source[i];
    return value;
}

CarCinematicScreen* screenRadialBlurScreen(ScreenRadialBlur* radialBlur, int32_t seat)
{
    if (!radialBlur || !radialBlur->cameras || seat < 0 || seat >= 3) return NULL;
    const GameSession* session = radialBlur->cameras->session;
    if (session && session->state == 4 && session->viewSelection) {
        if (seat != session->viewSelection->seat) return NULL;
        return &radialBlur->cameras->screens[1];
    }
    return &radialBlur->cameras->screens[seat + 1];
}

void screenRadialBlurStartScreen(ScreenRadialBlur* radialBlur, CarCinematicScreen* screen)
{
    if (!radialBlur || !radialBlur->cameras || !screen) return;
    const GameSession* session = radialBlur->cameras->session;
    if (session && session->state == 7) return;
    const ptrdiff_t index = screen - radialBlur->cameras->screens - 1;
    if (index < 0 || index >= 4) return;
    screen->radialBlurTexture = radialBlur->texture;
    radialBlur->firstAmount[index] = 0;
    radialBlur->secondAmount[index] = 160;
}

void screenRadialBlurStart(ScreenRadialBlur* radialBlur, int32_t seat)
{
    CarCinematicScreen* screen = screenRadialBlurScreen(radialBlur, seat);
    if (screen) screenRadialBlurStartScreen(radialBlur, screen);
}

void screenRadialBlurStop(ScreenRadialBlur* radialBlur, int32_t seat)
{
    CarCinematicScreen* screen = screenRadialBlurScreen(radialBlur, seat);
    if (screen) screenRadialBlurStopScreen(screen);
}

void screenRadialBlurSetAmounts(ScreenRadialBlur* radialBlur, int32_t seat, float first, float second)
{
    if (!radialBlur || seat < 0 || seat >= 4) return;
    const auto normalizedByte=[](float amount) -> uint8_t {
        if (!std::isfinite(amount)) return 0;
        return static_cast<uint8_t>(static_cast<int32_t>(
            std::clamp(amount,0.0f,1.0f)*255.0f));
    };
    radialBlur->firstAmount[seat] = normalizedByte(first);
    radialBlur->secondAmount[seat] = normalizedByte(second);
}

// PAL10F1A8..10F1B0: revoke the borrowed source texture when blur stops.
void screenRadialBlurStopScreen(CarCinematicScreen* screen)
{
    screen->radialBlurTexture = nullptr;
}

void editorMarkerSolidBounds(const EditorMarkerSolid* solid,float minimum[3],float maximum[3])
{
    const float minimumX=solid->minimum[0];
    const float minimumY=solid->minimum[1];
    const float minimumZ=solid->minimum[2];
    const float maximumZ=solid->maximum[2];
    const float maximumX=solid->maximum[0];
    const float maximumY=solid->maximum[1];
    minimum[2]=minimumZ;
    minimum[0]=minimumX;
    minimum[1]=minimumY;
    maximum[2]=maximumZ;
    maximum[0]=maximumX;
    maximum[1]=maximumY;
}

int32_t ecstasyClassifyBounds(const float minimum[3],const float maximum[3],const float matrix[16])
{
#if defined(_M_X64) || defined(__SSE2__)
    // Native x64 SIMD evaluates the same four component lanes together.
    // Keep the original base + X/Y/Z edge order (including negative W and
    // boundary rounding); replacing it with extracted planes is not equivalent.
    const auto mx=_mm_loadu_ps(matrix),my=_mm_loadu_ps(matrix+4),mz=_mm_loadu_ps(matrix+8);
    const auto first=_mm_add_ps(_mm_mul_ps(mx,_mm_set1_ps(minimum[0])),
        _mm_mul_ps(my,_mm_set1_ps(minimum[1])));
    const auto base=_mm_add_ps(_mm_add_ps(first,_mm_mul_ps(mz,_mm_set1_ps(minimum[2]))),
        _mm_loadu_ps(matrix+12));
    const auto xStep=_mm_mul_ps(mx,_mm_set1_ps(maximum[0]-minimum[0]));
    const auto yStep=_mm_mul_ps(my,_mm_set1_ps(maximum[1]-minimum[1]));
    const auto zStep=_mm_mul_ps(mz,_mm_set1_ps(maximum[2]-minimum[2]));
    const __m128 corners[4]={base,_mm_add_ps(base,xStep),
        _mm_add_ps(_mm_add_ps(base,xStep),yStep),_mm_add_ps(base,yStep)};
    const auto sign=_mm_set1_ps(-0.0f);
    std::uint32_t any=0,common=63;
    for(int layer=0;layer<2;++layer)for(int corner=0;corner<4;++corner) {
        const auto point=layer ? _mm_add_ps(corners[corner],zStep):corners[corner];
        const auto limit=_mm_andnot_ps(sign,_mm_shuffle_ps(point,point,_MM_SHUFFLE(3,3,3,3)));
        const auto positive=static_cast<std::uint32_t>(_mm_movemask_ps(_mm_cmpgt_ps(point,limit)))&7u;
        const auto negative=static_cast<std::uint32_t>(_mm_movemask_ps(_mm_cmplt_ps(point,_mm_xor_ps(limit,sign))))&7u;
        const auto flags=positive|(negative<<3u);
        any|=flags;common&=flags;
        // Once two corners disagree, later corners cannot restore a common
        // outside plane or remove an already-observed outside component.
        if(any && !common)return 1;
    }
    return any==0 ? 2:common==0 ? 1:0;
#else
    float base[4],xStep[4],yStep[4],zStep[4];
    const float x=maximum[0]-minimum[0],y=maximum[1]-minimum[1],z=maximum[2]-minimum[2];
    for (int axis=0;axis<4;++axis) {
        const float first=matrix[axis]*minimum[0]+matrix[4+axis]*minimum[1];
        base[axis]=(first+matrix[8+axis]*minimum[2])+matrix[12+axis];
        xStep[axis]=matrix[axis]*x;yStep[axis]=matrix[4+axis]*y;zStep[axis]=matrix[8+axis]*z;
    }
    // Source constructs a base corner and three edge deltas, then clips
    // the eight additions. Re-transforming eight positions changes rounding.
    float corners[4][4];
    for (int axis=0;axis<4;++axis) {
        corners[0][axis]=base[axis];
        corners[1][axis]=base[axis]+xStep[axis];
        corners[2][axis]=corners[1][axis]+yStep[axis];
        corners[3][axis]=base[axis]+yStep[axis];
    }
    uint32_t any=0,common=63;
    for (int layer=0;layer<2;++layer)for (int corner=0;corner<4;++corner) {
        float point[4];
        for (int axis=0;axis<4;++axis)point[axis]=layer ? corners[corner][axis]+zStep[axis] : corners[corner][axis];
        const float limit=std::fabs(point[3]);uint32_t flags=0;
        for (int axis=0;axis<3;++axis) {
            if (point[axis]>limit)flags|=1u<<(axis*2);
            if (point[axis]<-limit)flags|=2u<<(axis*2);
        }
        any|=flags;common&=flags;
    }
    return any==0 ? 2 : common==0 ? 1 : 0;
#endif
}

int32_t ecstasyClassifySourceBounds(const float minimum[3],const float maximum[3],const float matrix[16])
{
    // Imported triangle packets use homogeneous clipping. Taking abs(W), as
    // the PS2 scenery shortcut does, folds a bound across the eye plane.
    // Test each inward plane against the box's minimum and maximum support.
    bool intersects=false;
    for(int axis=0;axis<3;++axis)for(float sign:{-1.0f,1.0f}) {
        float minimumDistance=matrix[15]+sign*matrix[12+axis];
        float maximumDistance=minimumDistance;
        for(int coordinate=0;coordinate<3;++coordinate) {
            const float coefficient=matrix[4*coordinate+3]+sign*matrix[4*coordinate+axis];
            const float lo=coefficient>=0.0f?minimum[coordinate]:maximum[coordinate];
            const float hi=coefficient>=0.0f?maximum[coordinate]:minimum[coordinate];
            minimumDistance+=coefficient*lo;
            maximumDistance+=coefficient*hi;
        }
        if(maximumDistance<0.0f)return 0;
        intersects|=minimumDistance<=0.0f;
    }
    return intersects?1:2;
}

namespace {
template<class CullStrip>
bool stripFacingVisible(const CullStrip& strip,const float facing[4],
    float halfFieldOfView,bool forceMode)
{
    const float x=static_cast<float>(strip.cullDirectionXY[0])*0.00006103515625f;
    const float y=static_cast<float>(strip.cullDirectionXY[1])*0.00006103515625f;
    const float z=static_cast<float>(strip.autoKProjection)*0.00006103515625f;
    float dot=x*facing[0]+y*facing[1];dot=dot+z*facing[2];
    const auto sineAngle=vectorArcSineAngle(dot);
    const auto angle=static_cast<uint16_t>(16384u-sineAngle);
    const float degrees=static_cast<float>(angle)*0.0054931640625f;
    const int32_t authoredAngle=strip.autoKAngle<32768u ? strip.autoKAngle :
        static_cast<int32_t>(strip.autoKAngle)-65536;
    // Actual10D1C8 scales the unsigned angle in mode2.10D2D8 instead
    // passes the signed lane without this scale in mode1/3.
    const float cone=forceMode ? static_cast<float>(strip.autoKAngle)*0.0054931640625f :
        static_cast<float>(authoredAngle);
    const float threshold=(90.0f-halfFieldOfView)-cone;
    return !(degrees<threshold);
}

void classifyStrips(std::vector<EcstasyVisibleStrip>& output,const EditorMarkerModel& model,
    const CarCinematicScreen& screen,const float localToClip[16],const float localToWorld[16],
    int32_t mode,bool angular)
{
    const auto& geometry=*model.solid->geometry;
    const auto& strips=geometry.strips;
    // Decoded/duplicated assets share this immutable compact table. Explicit
    // programmatic geometry without a table still uses its canonical strips.
    const auto* compact=geometry.nativeCullStrips && geometry.nativeCullStrips->size()==strips.size() ?
        geometry.nativeCullStrips.get():nullptr;
    float facing[4]{};
    if (angular) {
        // PAL10D0AC..10D0F0 transforms the world direction by the general
        // inverse. Scaled and quantized scenery matrices need not be orthogonal.
        float inverse[16];afxMatrixInverse(inverse,localToWorld);
        const float negativeForward[4]={-screen.forward[0],-screen.forward[1],-screen.forward[2],0};
        eMulVector4(facing,inverse,negativeForward);
    }
    if (mode!=1 && mode!=2 && mode!=3)return;
    const int32_t intersectClass=mode==3 ? 2 : mode;
    const auto classifyInputs=[&](const auto& strip) {
        int32_t classification=2;
        if (mode!=2) {
            classification=ecstasyClassifyBounds(strip.minimum.data(),strip.maximum.data(),localToClip);
            if (classification==1)classification=intersectClass;
        }
        if (!classification)return int32_t{0};
        if (angular && (strip.flags&0x1000u) &&
            !stripFacingVisible(strip,facing,screen.fieldOfViewDegrees*0.5f,mode==2))return int32_t{0};
        return classification;
    };
    const auto classify=[&](std::size_t index) {
        if(strips[index].pcTrack) {
            if(mode==2)return int32_t{2};
            return ecstasyClassifySourceBounds(strips[index].minimum.data(),strips[index].maximum.data(),localToClip);
        }
        return compact ? classifyInputs((*compact)[index]):classifyInputs(strips[index]);
    };
    // The final loop never assigns its previous-class register after
    // resetting it to-1. Preserve every original one-strip run and its
    // index order; only the independent bound/cone calculations run apart.
    if(strips.size()<512 || hp2::NativeSceneExecutingJobs() ||
        hp2::NativeSceneEffectiveHardwareConcurrency()<2) {
        for(std::size_t index=0;index<strips.size();++index) {
            const auto classification=classify(index);
            if(classification)output.push_back({static_cast<std::uint16_t>(index),1,
                static_cast<std::int16_t>(classification)});
        }
        return;
    }
    output.resize(strips.size());
    hp2::RunNativeSceneJobs(strips.size(),[&](std::size_t index) {
        const auto classification=classify(index);
        output[index]={static_cast<std::uint16_t>(index),static_cast<std::uint16_t>(classification ? 1:0),
            static_cast<std::int16_t>(classification)};
    },512);
    output.erase(std::remove_if(output.begin(),output.end(),
        [](const EcstasyVisibleStrip& run){return run.count==0;}),output.end());
}
}

bool ecstasyDetermineVisibleStrips(std::vector<EcstasyVisibleStrip>& output,
    const EditorMarkerModel& model,const CarCinematicScreen& screen,
    const float localToWorld[16],bool forceVisible,int32_t mode)
{
    output.clear();
    if (!model.solid)return false;
    hp2::Require(model.solid->geometry!=nullptr,"Visible model has no same-owner decoded geometry");
    const auto count=model.solid->geometry->strips.size();
    const auto all=[&](int32_t classification) {
        if (count)output.push_back({0,static_cast<uint16_t>(count),static_cast<std::int16_t>(classification)});
    };
    float screenClip[16],clip[16];
    const auto& strips=model.solid->geometry->strips;
    if(!strips.empty() && strips.front().pcTrack) {
        if(mode==2)all(2);
        else {
            ecstasyViewLocalToScreenClip(&screen,screenClip,localToWorld);
            const auto classification=ecstasyClassifySourceBounds(model.solid->minimum,model.solid->maximum,screenClip);
            if(classification==2)all(2);
            else if(classification==1)classifyStrips(output,model,screen,screenClip,localToWorld,1,false);
        }
        return !output.empty();
    }
    if (mode==2) {
        if (model.solid->renderFlags&0x1000u) {
            ecstasyViewLocalToClip(&screen,clip,localToWorld);
            classifyStrips(output,model,screen,clip,localToWorld,2,true);
        } else all(2);
    } else {
        ecstasyViewLocalToScreenClip(&screen,screenClip,localToWorld);
        int32_t classification=ecstasyClassifyBounds(model.solid->minimum,model.solid->maximum,screenClip);
        if (!classification)return false;
        if (classification==1) {
            ecstasyViewLocalToClip(&screen,clip,localToWorld);
            classification=ecstasyClassifyBounds(model.solid->minimum,model.solid->maximum,clip);
        }
        if (forceVisible || classification==2)all(classification);
        else if (classification==1) {
            const bool angular=(model.solid->renderFlags&0x1000u)!=0;
            classifyStrips(output,model,screen,angular ? clip : screenClip,localToWorld,1,angular);
        }
    }
    return !output.empty();
}

void editorMarkerModelBounds(const EditorMarkerModel* model,float minimum[3],float maximum[3])
{
    if (model->solid) editorMarkerSolidBounds(model->solid,minimum,maximum);
}

const EditorMarkerRigidAnimation* editorMarkerModelRigidAnimation(const EditorMarkerModel* model)
{
    return model->solid ? model->solid->rigidAnimation : nullptr;
}

void editorMarkerModelSetRigidAnimationFrame(EditorMarkerModel* model,int32_t frame,int32_t worldFrames)
{
    const uint32_t start = (static_cast<uint32_t>(worldFrames) -
        static_cast<uint32_t>(frame) * 2u) & 0x3fffu;
    model->rigidAnimationStart = static_cast<uint16_t>(start | 0x8000u);
}

void editorMarkerModelSetupVertexAnimation(EditorMarkerModel* model,int32_t worldFrames)
{
    if(!model->solid || !model->solid->vertexAnimation)return;
    const auto& animation=*model->solid->vertexAnimation;
    hp2::Require(animation.count>0 && animation.count<=64 && animation.framesPerSecond>0,
        "Vertex animation has no authored frame sequence");
    // PAL10DB70..10DBCC selects discrete geometry at30fps from the60Hz
    // world clock. The low14-bit start is shared with rigid animation. Use
    // native64-bit time arithmetic rather than a console multiply/divider;
    // preserve the source unsigned remainder choice for a negative start.
    const auto ticks=static_cast<int64_t>(worldFrames)-static_cast<int64_t>(model->rigidAnimationStart&0x3fffu);
    const auto sample=(ticks*static_cast<int64_t>(animation.framesPerSecond))/60;
    const auto remainder=sample%static_cast<int64_t>(animation.count);
    const auto index=static_cast<uint32_t>(remainder)%animation.count;
    hp2::Require(animation.frames[index]!=nullptr,"Vertex animation frame is unowned");
    model->solid=animation.frames[index];
}

int32_t editorMarkerModelRigidAnimationTime(const EditorMarkerModel* model,int32_t worldFrames)
{
    const uint16_t start = model->rigidAnimationStart;
    if (!start) return -1;
    const EditorMarkerRigidAnimation* animation = editorMarkerModelRigidAnimation(model);
    if (!animation || animation->frameCount <= 0 || animation->frameDuration <= 0) return -1;
    const int32_t time = static_cast<int32_t>((static_cast<uint32_t>(worldFrames) - start) & 0x3fffu);
    const int32_t duration = animation->frameCount * animation->frameDuration;
    if (start & 0x4000u) return time % duration;
    return time < duration ? time : -1;
}


#include <algorithm>
#include <cmath>
#include <cstring>
#include <set>
#include <map>
#include <string>

namespace hp2 {
namespace {
std::string text(const std::uint8_t* bytes,std::size_t capacity)
{
    const auto* end=std::find(bytes,bytes+capacity,std::uint8_t(0));
    Require(end!=bytes+capacity,"Editor asset name is not terminated");
    return {reinterpret_cast<const char*>(bytes),static_cast<std::size_t>(end-bytes)};
}

std::uint64_t decodeStripDrawDisableMask(const std::uint8_t* packet,std::size_t count)
{
    // Final PAL vuiReferenceStripper2A76E0 and its two transform workers
    // transport header X/Z/W through RINIT/RNEXT into XYZF2.W bit15 (ADC).
    // Y belongs to texture state. A reseed follows three already computed
    // position-W lanes; the native format decoder preserves that ordering.
    Require(count>0 && count<=48,"Solid strip exceeds the original 48-vertex packet schedule");
    const auto padded=(count+3u)&~std::size_t(3u);
    Require(packet[5]==padded/4u-1u,"Solid strip packet loop count disagrees with its vertex extent");
    const auto prefix=padded%16u;
    const std::size_t firstLane=(padded<16u || prefix) ? 0u:(padded==32u ? 2u:(padded==48u ? 0u:3u));
    auto random=ReadU32(packet+12+firstLane*4)&0x7fffffu;
    std::uint64_t mask{};
    for (std::size_t vertex=0;vertex<count;++vertex) {
        if (padded>32u && vertex==(prefix ? prefix:16u)+3u)
            random=ReadU32(packet+20)&0x7fffffu;
        if (padded>16u && vertex==padded-16u+3u)
            random=ReadU32(packet+24)&0x7fffffu;
        random=((random<<1)^((random>>4)&1u)^((random>>22)&1u))&0x7fffffu;
        mask|=std::uint64_t((random>>15)&1u)<<vertex;
    }
    return mask;
}

std::unique_ptr<EditorMarkerSolidGeometry> decodeSolidGeometry(const std::vector<std::uint8_t>& bytes,
    const std::uint8_t* header,const Chunk& table,const Chunk& packets,const Chunk& textures,const Chunk& materials)
{
    auto geometry=std::make_unique<EditorMarkerSolidGeometry>();
    geometry->vertexCount=static_cast<std::int16_t>(ReadU16(header+0x38));
    Require(geometry->vertexCount>=0,"Solid vertex count is outside its signed extent");
    if (textures.id) {
        Require(textures.size%8==0,"Solid texture table has a partial binding");
        for (std::size_t offset=0;offset<textures.size;offset+=8)
            geometry->textures.push_back({ReadU32(bytes.data()+textures.payloadOffset+offset),nullptr});
    }
    const auto strips=ReadU16(header+0x34);
    Require(strips<=32767,"Solid strip count is outside its signed extent");
    if (!strips)return geometry;
    Require(table.id && packets.id,"Solid strips are missing their real packet streams");
    const auto tableBegin=(table.payloadOffset+15u)&~std::size_t(15u);
    const auto packetBegin=(packets.payloadOffset+15u)&~std::size_t(15u);
    Require(tableBegin<=table.endOffset && std::size_t(strips)*64<=table.endOffset-tableBegin,
        "Solid strip table is truncated");
    const auto read=[&](std::size_t offset) {
        Require(offset<=packets.endOffset && packets.endOffset-offset>=4,"Solid vertex stream is truncated");
        return ReadNativeRenderFloat(bytes.data()+offset);
    };
    for (std::size_t index=0;index<strips;++index) {
        const auto* record=bytes.data()+tableBegin+index*64;
        EditorMarkerSolidGeometry::Strip strip{};
        std::memcpy(&strip.textureIndex,record,1);
        for (std::size_t axis=0;axis<3;++axis) {
            strip.minimum[axis]=ReadNativeRenderFloat(record+0x10+axis*4);
            strip.maximum[axis]=ReadNativeRenderFloat(record+0x20+axis*4);
        }
        strip.flags=ReadU16(record+0xe);
        for (std::size_t axis=0;axis<2;++axis) {
            const auto word=ReadU16(record+0x30+axis*2);
            std::memcpy(&strip.cullDirectionXY[axis],&word,sizeof(word));
        }
        strip.textureScales={ReadU16(record+4),ReadU16(record+6)};
        const auto projection=ReadU16(record+0x34);std::memcpy(&strip.autoKProjection,&projection,2);
        strip.autoKAngle=ReadU16(record+0x36);strip.autoKScale=ReadNativeRenderFloat(record+0x38);
        const auto packet=packetBegin+ReadU32(record+8);
        Require(packet>=packetBegin && packet<=packets.endOffset && packets.endOffset-packet>=28,
            "Solid strip points outside its retained packet chunk");
        const std::size_t count=bytes[packet+4];
        Require(count==record[0x1d],"Strip and packet vertex counts disagree");
        strip.drawDisableMask=decodeStripDrawDisableMask(bytes.data()+packet,count);
        std::size_t emittedPolygons{};
        for (std::size_t vertex=2;vertex<count;++vertex)
            if (!(strip.drawDisableMask&(std::uint64_t(1)<<vertex)))++emittedPolygons;
        Require(emittedPolygons==record[0x1e],"Solid strip ADC topology disagrees with its authored polygon count");
        // RenderStrips10E01C reads the signed material selector stored in
        // the strip header's otherwise unused bounds-W lane, not VIFbyte7.
        std::memcpy(&strip.lightMaterialIndex,record+0x1f,1);
        strip.positions.resize(count);strip.textureCoordinates.resize(count);strip.colors.resize(count);
        const auto fullPositions=(count/4)*4;
        const auto stBegin=packet+28+count*12+4+(count>=4 && count%4 ? 4 : 0);
        const auto colorBegin=stBegin+count*8+8+(count>=2 && count%2 ? 4 : 0);
        Require(colorBegin<=packets.endOffset,"Solid color command leaves its packet");
        const auto colorCommand=ReadU32(bytes.data()+colorBegin-4);
        const bool rgbaColors=(colorCommand&0xff00ffffu)==0x6e00c034u;
        const auto colorBytes=rgbaColors?4u:2u;
        if(rgbaColors){Require(((colorCommand>>16)&255u)==count,"V4_8 color count differs from its strip");strip.sourceColors.resize(count);}
        Require(colorBegin<=packets.endOffset && count*colorBytes<=packets.endOffset-colorBegin,
            "Solid RGB555 stream is truncated");
        for (std::size_t vertex=0;vertex<count;++vertex) {
            auto xyz=packet+28;
            const auto lane=vertex%4;
            if (vertex<fullPositions) {
                xyz+=(vertex/4)*48+4;
                for (std::size_t axis=0;axis<3;++axis)
                    strip.positions[vertex][axis]=read(xyz+axis*16+lane*4);
            } else {
                if (count>=4)xyz+=(vertex/4)*48+4;
                xyz+=4;
                for (std::size_t axis=0;axis<3;++axis)
                    strip.positions[vertex][axis]=read(xyz+(axis*(count%4)+lane)*4);
            }
            std::size_t s,t;
            if (vertex<(count/2)*2) {
                const auto at=stBegin+(vertex/2)*16+4;
                s=at+(vertex%2 ? 12 : 0);t=at+(vertex%2 ? 8 : 4);
            } else {
                s=stBegin+(count>=2 ? (vertex/2)*16+4 : 0)+4;t=s+4;
            }
            strip.textureCoordinates[vertex]={read(s),read(t)};
            if(rgbaColors) {
                auto& color=strip.sourceColors[vertex];std::memcpy(color.data(),bytes.data()+colorBegin+vertex*4,4);
                strip.colors[vertex]=static_cast<std::uint16_t>(std::lround(color[0]*16.0f/255.0f)|
                    (std::lround(color[1]*16.0f/255.0f)<<5)|(std::lround(color[2]*16.0f/255.0f)<<10));
            }else strip.colors[vertex]=ReadU16(bytes.data()+colorBegin+vertex*2);
        }
        if(strip.flags&0x1c0u) {
            const auto normalCommand=(colorBegin+count*colorBytes+3u)&~std::size_t(3u);
            Require(normalCommand<=packets.endOffset && packets.endOffset-normalCommand>=4,
                "Lit solid strip has no authored normal stream");
            const auto command=ReadU32(bytes.data()+normalCommand);
            const auto vectors=3u*((count+3u)/4u);
            Require((command&0xff00ffffu)==0x6e00805cu && ((command>>16)&255u)==vectors,
                "Solid normal stream differs from released signed V4_8 TOPS+5C");
            Require(vectors*4<=packets.endOffset-normalCommand-4,
                "Solid signed normal payload is truncated");
            strip.normals.resize(count);
            constexpr float normalScale=0.007874015718698502f; // PAL VU immediate3C010204
            for(std::size_t vertex=0;vertex<count;++vertex)
                for(std::size_t axis=0;axis<3;++axis) {
                    std::int8_t value;
                    std::memcpy(&value,bytes.data()+normalCommand+4+(vertex/4)*12+axis*4+vertex%4,1);
                    strip.normals[vertex][axis]=static_cast<float>(value)*normalScale;
                }
        }
        // Keep the original decoded strip immutable and prepare its native
        // index topology once, not once per camera, lighting or alpha pass.
        strip.PrepareNativeTopology();
        strip.StampNativeVertexRevision();
        geometry->strips.push_back(std::move(strip));
    }
    std::size_t decodedVertices=0;
    for (const auto& strip:geometry->strips)decodedVertices+=strip.positions.size();
    Require(decodedVertices==static_cast<std::size_t>(geometry->vertexCount),
        "Solid vertex header does not match its decoded strips");
    const auto count=ReadU16(header+0xae);
    if (count) {
        Require(materials.id!=0,"Solid light-material table is missing");
        const auto start=(materials.payloadOffset+15u)&~std::size_t(15u);
        Require(start<=materials.endOffset && std::size_t(count)*8<=materials.endOffset-start,
            "Solid light-material bindings are truncated");
        for (std::size_t index=0;index<count;++index)
            geometry->lightMaterialKeys.push_back(ReadU32(bytes.data()+start+index*8));
    }
    geometry->PrepareNativeCulling();
    return geometry;
}
} // namespace

TrackRouteEditorResources::TrackRouteEditorResources(const std::vector<std::uint8_t>& ingame,
    EditorMarkerResources* registry,const NativeTrackWorldFrame& frame)
    : authored_(ingame)
{
    std::map<std::uint32_t,std::uint32_t> inheritedAnimations;
    std::vector<std::pair<std::uint32_t,std::size_t>> textureChunks;
    const auto visit=[&](const auto& self,std::size_t begin,std::size_t size,unsigned depth)->void {
        Require(depth<=32,"Editor asset nesting exceeds 32 levels");
        for(const auto& chunk:ReadChunks(authored_,begin,size)){
            if(chunk.id==0x80034002u){
                Chunk header{},rigid{},labels{},stripTable{},stripPackets{},textureTable{},materials{},tree{},pcTrack{},pcTrackOwners{};
                for(const auto& child:ReadChunks(authored_,chunk.payloadOffset,chunk.size)) {
                    if(child.id==0x34003u){Require(!header.id,"Editor model repeats its header");header=child;}
                    else if(child.id==0x34012u){Require(!rigid.id,"Model repeats its rigid animation");rigid=child;}
                    else if(child.id==0x34011u){Require(!labels.id,"Model repeats its frame labels");labels=child;}
                    else if(child.id==0x34004u){Require(!stripTable.id,"Model repeats its strip table");stripTable=child;}
                    else if(child.id==0x34005u){Require(!stripPackets.id,"Model repeats its strip packets");stripPackets=child;}
                    else if(child.id==0x34006u){Require(!textureTable.id,"Model repeats its texture table");textureTable=child;}
                    else if(child.id==0x3401du){Require(!materials.id,"Model repeats its light-material table");materials=child;}
                    else if(child.id==0x34007u){Require(!tree.id,"Model repeats its animation tree");tree=child;}
                    else if(child.id==0x34032u){Require(!pcTrack.id,"Model repeats PC-track technique data");pcTrack=child;}
                    else if(child.id==0x34033u){Require(!pcTrackOwners.id,"Model repeats PC-track source owners");pcTrackOwners=child;}
                }
                Require(header.id!=0,"Editor model has no header");
                const std::size_t start=(header.payloadOffset+15u)&~std::size_t(15u);
                Require(start<=header.endOffset&&header.endOffset-start>=192,"Editor model header is truncated");
                const auto* record=authored_.data()+start;
                const auto name=text(record+16,24);
                const auto key=ReadU32(record+8);
                // Shipped scenery stores truncated display names. The
                // authored key, rather than a hash of that name, is the
                // lookup identity. Repeated keys retain source load order.
                (void)name;
                EditorMarkerSolid model{};
                model.key=key;
                std::memcpy(model.name,record+16,sizeof(model.name));
                model.resourceFlags=ReadU16(record+0x30);
                model.renderFlags=ReadU16(record+0x32);
                model.authoredGeometry=authored_.data()+chunk.payloadOffset;
                model.authoredGeometrySize=chunk.size;
                for(int axis=0;axis<3;++axis){model.minimum[axis]=ReadNativeRenderFloat(record+64+axis*4);model.maximum[axis]=ReadNativeRenderFloat(record+80+axis*4);}
                for(int axis=0;axis<3;++axis)model.origin[axis]=ReadNativeRenderFloat(record+0x90+axis*4);
                for(int lane=0;lane<16;++lane)model.positionMatrix[lane]=ReadNativeRenderFloat(record+0x60+lane*4);
                auto geometry=decodeSolidGeometry(authored_,record,stripTable,stripPackets,textureTable,materials);
                if(pcTrack.id) {
                    const auto trackBegin=(pcTrack.payloadOffset+15u)&~std::size_t(15u);
                    Require(trackBegin<=pcTrack.endOffset && pcTrack.endOffset-trackBegin>=16,"PC-track header is truncated");
                    const auto* data=authored_.data()+trackBegin;
                    const auto version=ReadU32(data),count=ReadU32(data+4),vertices=ReadU32(data+8),recordBytes=ReadU32(data+12);
                    Require(version==1 && recordBytes==256 && count==geometry->strips.size(),"Unsupported PC-track resource schema");
                    Require(count<=(pcTrack.endOffset-trackBegin-16)/recordBytes,"PC-track records exceed owner");
                    const auto extra=trackBegin+16+std::size_t(count)*recordBytes;
                    Require(vertices<=(pcTrack.endOffset-extra)/24 && extra+std::size_t(vertices)*24==pcTrack.endOffset,
                        "PC-track UV data has an invalid exact extent");
                    std::size_t consumed=0;
                    for(std::size_t index=0;index<count;++index) {
                        auto& strip=geometry->strips[index];const auto* row=data+16+index*recordBytes;
                        auto track=std::make_shared<EditorMarkerSolidGeometry::PcTrackStrip>();
                        track->technique=ReadU32(row);track->uvCount=ReadU32(row+4);
                        const auto vertexCount=ReadU32(row+8),uvOffset=ReadU32(row+44);
                        Require(track->technique>=1 && track->technique<=8 && track->uvCount<=4 &&
                            vertexCount==strip.positions.size() && uvOffset==consumed*24,
                            "PC-track technique/vertex/UV owner mismatch");
                        const std::uint32_t requiredUvs[]={0,1,2,3,4,0,1,1,3};
                        Require(track->uvCount==requiredUvs[track->technique],"PC-track technique has the wrong source UV layout");
                        track->alphaCompare=ReadU32(row+12);track->alphaReference=ReadU32(row+16);
                        track->depthCompare=ReadU32(row+20);track->depthWrite=ReadU32(row+24);
                        track->sourceBlend=ReadU32(row+28);track->destinationBlend=ReadU32(row+32);
                        track->cullEnable=ReadU32(row+36);track->cullMode=ReadU32(row+40);
                        track->layer=ReadU32(row+64);track->order=ReadU32(row+68);
                        track->textureEnabled=ReadU32(row+72)!=0;track->blendEnabled=ReadU32(row+76)!=0;
                        Require(ReadU32(row+80)<=1,"Invalid PC-track source sky owner");track->sourceSky=ReadU32(row+80)!=0;
                        for(std::size_t axis=0;axis<2;++axis) {
                            track->scrollRate[axis]=ReadNativeRenderFloat(row+84+axis*4);
                            Require(std::isfinite(track->scrollRate[axis]) &&
                                (track->technique==7 || track->scrollRate[axis]==0),"Invalid source track scroll constant");
                        }
                        Require(track->alphaCompare<=8 && track->alphaReference<=255 && track->depthCompare<=8 &&
                            (track->depthWrite<=1 || track->depthWrite==UINT32_MAX) &&
                            ((track->sourceBlend==5 && (track->destinationBlend==6 || track->destinationBlend==2)) ||
                             (track->sourceBlend==2 && track->destinationBlend==1)) && track->cullEnable<=1 && track->cullMode<=1,
                            "Unsupported source PC-track raster state");
                        for(std::size_t stage=0;stage<4;++stage) {
                            track->textureKeys[stage]=ReadU32(row+48+stage*4);const auto* sampler=row+96+stage*32;
                            auto& target=track->samplers[stage];target.addressU=ReadU32(sampler);target.addressV=ReadU32(sampler+4);
                            target.minFilter=ReadU32(sampler+8);target.magFilter=ReadU32(sampler+12);target.mipFilter=ReadU32(sampler+16);
                            target.lodBias=ReadNativeRenderFloat(sampler+20);target.anisotropy=ReadU32(sampler+24);target.border=ReadU32(sampler+28);
                            Require((target.addressU==1 || target.addressU==3) && (target.addressV==1 || target.addressV==3) &&
                                target.minFilter==2 && target.magFilter==2 && target.mipFilter==2 && target.anisotropy==1,
                                "Unsupported source PC-track sampler state");
                            // PC configure_display sets the global EAGL override to
                            // bits 0xbf666666. bind_texture replaces each TAR bias
                            // with that value before D3DTSS_MIPMAPLODBIAS. Retain
                            // the effective sampler here; stock PS2 never enters
                            // this explicit imported-track strip decoder.
                            target.lodBias=-0.9f;
                        }
                        if(!track->textureEnabled)Require(track->technique==5 && strip.textureIndex<0 &&
                            std::all_of(track->textureKeys.begin(),track->textureKeys.end(),[](auto key){return key==0;}),
                            "Only source NamedGouraud may omit all texture owners");
                        Require(vertexCount<=vertices-consumed,"PC-track UV span exceeds declared vertices");
                        track->extraUv.resize(vertexCount);
                        for(std::size_t v=0;v<vertexCount;++v)for(std::size_t lane=0;lane<6;++lane)
                            track->extraUv[v][lane]=ReadNativeRenderFloat(authored_.data()+extra+uvOffset+v*24+lane*4);
                        if(track->technique==6 && frame.sourceMirrored) {
                            // Original enable_mirror_indices selects EAGL
                            // Mirror group1 only for its authored computation
                            // owner. Its VS is U=v2.w-v2.x; 2D TEX1 supplies
                            // v2.w=1. Other source methods retain their UVs.
                            for(auto& uv:strip.textureCoordinates)uv[0]=1.0f-uv[0];
                            strip.StampNativeVertexRevision();
                        }
                        consumed+=vertexCount;strip.pcTrack=std::move(track);
                    }
                    Require(consumed==vertices,"PC-track UV owner contains unreferenced vertices");
                }
                if(pcTrackOwners.id) {
                    Require(pcTrack.id && pcTrackOwners.size>=24,"Source track aliases lack technique/header owner");
                    const auto* data=authored_.data()+pcTrackOwners.payloadOffset;
                    const auto version=ReadU32(data+4),compartment=ReadU32(data+8),count=ReadU32(data+12),aliases=ReadU32(data+16);
                    const std::size_t stride=version==1?16:24,extent=24+std::size_t(aliases)*stride;
                    Require(ReadU32(data)==0x314f4350u && (version==1 || version==2) && compartment<64 &&
                        count==geometry->strips.size() && ReadU32(data+20)==0 &&
                        extent<=pcTrackOwners.size && pcTrackOwners.size-extent<=8 &&
                        (version==2 || extent==pcTrackOwners.size) &&
                        std::all_of(data+extent,data+pcTrackOwners.size,[](auto value){return value==0;}),
                        "Invalid source track alias schema/extent");
                    for(auto& strip:geometry->strips)strip.pcTrack->sourceCompartment=compartment;
                    std::uint64_t previous=0;
                    for(std::size_t index=0;index<aliases;++index) {
                        const auto* row=data+24+index*stride;
                        const auto stripIndex=ReadU32(row),triangle=ReadU32(row+4);
                        const auto owners=std::uint64_t(ReadU32(row+8))|(std::uint64_t(ReadU32(row+12))<<32);
                        const auto footprint=version==2 ? std::uint64_t(ReadU32(row+16))|(std::uint64_t(ReadU32(row+20))<<32):0;
                        const auto identity=(std::uint64_t(stripIndex)<<32)|triangle;
                        Require(stripIndex<count && triangle>=2 && triangle<geometry->strips[stripIndex].positions.size() &&
                            (owners || footprint) && (!owners || ((owners&(std::uint64_t{1}<<compartment)) && (owners&(owners-1)))) &&
                            !(footprint&(std::uint64_t{1}<<compartment)) &&
                            (!index || identity>previous),"Source track alias triangle/identity/owners invalid");
                        auto& track=*geometry->strips[stripIndex].pcTrack;
                        if(owners) {
                            if(track.overlapOwners.empty())track.overlapOwners.resize(geometry->strips[stripIndex].positions.size());
                            track.overlapOwners[triangle]=owners;
                        }
                        if(footprint) {
                            if(track.footprintOwners.empty())track.footprintOwners.resize(geometry->strips[stripIndex].positions.size());
                            track.footprintOwners[triangle]=footprint;
                        }
                        previous=identity;
                    }
                }
                if(pcTrack.id && frame.reflectLegacyY) {
                    // Only imported PC course solids use the selected world
                    // frame. Native car/driver/shared helicopter assets keep
                    // their existing model coordinates and animation owners.
                    frame.Bounds(model.minimum,model.maximum);frame.Point(model.origin);
                    frame.Matrix(model.positionMatrix);
                    for(auto& strip:geometry->strips) {
                        frame.Bounds(strip.minimum.data(),strip.maximum.data());
                        for(auto& vertex:strip.positions)frame.Point(vertex.data());
                        for(auto& normal:strip.normals)frame.Vector(normal.data());
                        strip.cullDirectionXY[1]=static_cast<std::int16_t>(-static_cast<std::int32_t>(strip.cullDirectionXY[1]));
                        // Vertex/ADC/PCO1 triangle order and every UV stay exact.
                        // An odd world reflection reverses GPU winding once.
                        strip.pcTrack->cullMode^=1u;
                        strip.StampNativeVertexRevision();
                    }
                    geometry->PrepareNativeCulling();
                }
                model.geometry=geometry.get();geometry_.push_back(std::move(geometry));
                // Actual LoaderSolidList10389C derives the embedded tree from
                // its aligned payload/96. The leaf10CA80 exposes this owner.
                // A static model without34007 retains its authored zero count.
                const auto authoredNodeCount=ReadU32(record+0xa0);
                Require(authoredNodeCount<=static_cast<std::uint32_t>(INT32_MAX),"Animation tree count exceeds signed range");
                model.animationTree.nodeCount=static_cast<std::int32_t>(authoredNodeCount);
                if (tree.id) {
                    const auto nodes=(tree.payloadOffset+15u)&~std::size_t(15u);
                    Require(nodes<=tree.endOffset,"Animation tree alignment exceeds payload");
                    const auto bytes=tree.endOffset-nodes;
                    Require(bytes/96<=static_cast<std::size_t>(INT32_MAX),"Animation tree node count exceeds signed range");
                    model.animationTree.nodeCount=static_cast<std::int32_t>(bytes/96);
                    model.animationTree.authoredNodes=authored_.data()+nodes;
                    model.animationTree.authoredBytes=bytes;
                } else Require(!authoredNodeCount,"Animation tree has no retained node payload");
                if (rigid.id) {
                    const std::size_t animationStart=(rigid.payloadOffset+15u)&~std::size_t(15u);
                    Require(animationStart<=rigid.endOffset && rigid.endOffset-animationStart>=48,"Rigid animation header is truncated");
                    const auto* data=authored_.data()+animationStart;
                    auto animation=std::make_unique<RigidAnimationStorage>();
                    const uint16_t count=ReadU16(data);
                    std::memcpy(&animation->native.frameCount,&count,sizeof(count));
                    std::memcpy(&animation->native.frameDuration,data+3,1);
                    std::memcpy(&animation->native.playbackType,data+2,1);
                    animation->native.key=ReadU32(data+4);
                    Require(animation->native.frameCount>0 && animation->native.frameDuration>0,
                        "Rigid animation dimensions must be positive");
                    const std::size_t lanes=std::size_t(animation->native.frameCount)*16u;
                    Require(lanes<=(rigid.endOffset-animationStart-48)/4,"Rigid animation matrix stream is truncated");
                    animation->matrices.resize(lanes);
                    for(std::size_t lane=0;lane<lanes;++lane)animation->matrices[lane]=ReadNativeRenderFloat(data+48+lane*4);
                    if(labels.id){
                        Require(labels.size%2==0,"Rigid animation label table has a partial element");
                        animation->labels.resize(labels.size/2);
                        for(std::size_t i=0;i<animation->labels.size();++i)
                            animation->labels[i]=ReadU16(authored_.data()+labels.payloadOffset+i*2);
                    }
                    animation->native.matrices=animation->matrices.data();
                    animation->native.labels=animation->labels.data();
                    animation->native.labelCount=animation->labels.size();
                    model.rigidAnimation=&animation->native;
                    rigidAnimations_.push_back(std::move(animation));
                }
                if (ReadU32(record+40)) inheritedAnimations.emplace(key,ReadU32(record+40));
                solids_.push_back(model);
            }else if(chunk.id==0xb0300001u || chunk.id==0xb0300100u){
                textureChunks.emplace_back(chunk.id,chunk.headerOffset);
            }else if(chunk.IsContainer())self(self,chunk.payloadOffset,chunk.size,depth+1);
        }
    };
    visit(visit,0,authored_.size(),0);
    native_.solids=solids_.data();native_.solidCount=solids_.size();
    if(registry)Require(editorMarkerResourcesAttach(registry,&native_),"Model catalogue is already registered");
    try {
    // The real texture class owns each retained descriptor and palette.
    // Do not decode another flat descriptor copy in this model resource.
    for (const auto& [kind,offset]:textureChunks) {
        if(kind==0xb0300001u)
            texturePacks_.push_back(std::make_unique<TexturePack>(texturePackRegistry,
                registry?*registry:native_,authored_,offset));
        else {
            // LoaderTexturePack100910 accepts version1 only; other versions
            // remain an explicitly uninstantiated authored resource.
            Require(offset<=authored_.size() && authored_.size()-offset>=20,
                "Texture animation pack header is truncated");
            if(ReadU32(authored_.data()+offset+16)==1)
                textureAnimationPacks_.push_back(std::make_unique<TextureAnimPack>(texturePackRegistry,
                    registry?*registry:native_,authored_,offset));
        }
    }
    lightMaterials_=std::make_unique<LightMaterialResources>(authored_,registry?*registry:native_);
    auto* root=registry?registry:&native_;
    if (root->catalogueRoot)root=root->catalogueRoot;
    for (auto& solid:solids_) {
        auto& geometry=*solid.geometry;
        if (root->resourceRegistry)geometry.FixTextureTable(*root->resourceRegistry);
        geometry.lightMaterials.resize(geometry.lightMaterialKeys.size());
        for (std::size_t index=0;index<geometry.lightMaterialKeys.size();++index) {
            auto* found=root->defaultLightMaterial;
            for (auto* catalogue=root->lightMaterialCatalogues;catalogue;catalogue=catalogue->next) {
                bool matched=false;
                for (const auto& material:catalogue->materials)
                    if (material.key==geometry.lightMaterialKeys[index]) {found=&material;matched=true;break;}
                if (matched)break;
            }
            geometry.lightMaterials[index]=found;
        }
    }
    for (auto& solid:solids_) {
        const auto inherited=inheritedAnimations.find(solid.key);
        if(inherited==inheritedAnimations.end())continue;
        const auto* source=findModelSolid(registry ? registry:&native_,inherited->second);
        if(source)solid.rigidAnimation=source->rigidAnimation;
    }
    // PAL103950..1039EC: identical0x10 solid keys form one ordered sequence,
    // at30fps with at most64 members; later members share the first rigid
    // animation. Native groups stay within their actual resource lifetime.
    // Concurrent/reloaded catalogues must never retain each other's solids.
    std::map<std::uint32_t,EditorMarkerVertexAnimation*> variants;
    for(auto& solid:solids_)if(solid.resourceFlags&0x10u) {
        auto& group=variants[solid.key];
        if(!group) {
            auto sequence=std::make_unique<EditorMarkerVertexAnimation>();
            sequence->framesPerSecond=30;group=sequence.get();
            vertexAnimations_.push_back(std::move(sequence));
        }else solid.rigidAnimation=group->frames[0]->rigidAnimation;
        if(group->count<64)group->frames[group->count++]=&solid;
        solid.vertexAnimation=group;
    }
    native_.solids=solids_.data();native_.solidCount=solids_.size();
    } catch (...) {
        editorMarkerResourcesDetach(&native_);
        throw;
    }
}

TrackRouteEditorResources::~TrackRouteEditorResources()
{
    if (!native_.catalogueRoot)ecstasyDeleteAllDuplicatedSolids(&native_);
    editorMarkerResourcesDetach(&native_);
}

} // namespace hp2

// Native counterpart of the counter producer in PAL eVblCallback111F58.
// GS FIELD, DMA page swaps and debug timing are platform-specific and are not
// claimed as a completed native eVblCallback. The Vulkan producer is still a
// required integration gate; this counter advances only on an explicit event.
namespace { std::atomic<std::uint32_t> graphicsVideoBlankCounter{0}; }
std::uint32_t graphicsVBlankCount() noexcept {
    return graphicsVideoBlankCounter.load(std::memory_order_acquire);
}

namespace hp2 {
namespace {
// Final2C79C0, indexed by the same GameTime mode as source GetVideoMode.
constexpr std::array<std::array<std::int32_t,2>,2> defaultDisplayOffsets{{{{56,27}},{{0,0}}}};
std::array<std::array<std::int32_t,2>,2> displayOffsets=defaultDisplayOffsets;
std::size_t DisplayModeIndex(const GameTime& clock)
{
    const auto mode=gameTimeGetVideoMode(&clock);
    Require(mode==HP2_VIDEO_PAL || mode==HP2_VIDEO_NTSC,"Display calibration has an invalid actual video mode");
    return static_cast<std::size_t>(mode);
}
}
void eSetScreenDisplayOffsets(const GameTime& clock,std::int32_t x,std::int32_t y)
{
    // Original setter stores signed words without a menu clamp.
    displayOffsets[DisplayModeIndex(clock)]={{x,y}};
}
void eGetScreenDisplayOffsets(const GameTime& clock,std::int32_t& x,std::int32_t& y)
{
    const auto& source=displayOffsets[DisplayModeIndex(clock)];x=source[0];y=source[1];
}
void EcstasyFrame::CaptureDisplayOffsets(const GameTime& clock)
{
    Require(phase_==Phase::Building,"Cannot change display offsets in a sealed graphics frame");
    const auto mode=DisplayModeIndex(clock);std::int32_t x{},y{};eGetScreenDisplayOffsets(clock,x,y);
    sourceDisplayExtent_={{512u,mode==HP2_VIDEO_PAL ? 512u:448u}};
    // CreateTextureContext108D80..108D9C uses WorldTimer, in4000Hz ticks.
    textureTime_=static_cast<float>(clock.worldTimer)*0.0002500000118743628f;
    // Native full-raster fit: the centered client area corresponds to the
    // source default display origin. PAL eSetDisplaySystem1030E8 chooses
    // 512x512 or512x448; released DISPLAY MAGH4 is five VCK per source
    // pixel, MAGV0 is one raster per pixel. We do not emulate CRT blanking,
    // its extra DW+1 clock, or the original four-line overscan crop.
    // Convert before subtraction so any persisted signed word is safe.
    displayTranslation_[0]=(static_cast<double>(x)-defaultDisplayOffsets[mode][0])/(512.0*5.0);
    displayTranslation_[1]=(static_cast<double>(y)-defaultDisplayOffsets[mode][1])/
        (mode==HP2_VIDEO_PAL ? 512.0:448.0);
}
void EcstasyFrame::AdvanceTextureAnimationsAfterCompletion(ResourceRegistry& resources,const GameTime& clock)
{
    Require(phase_==Phase::Building && !textureAnimationResources_,
        "Texture animation update was scheduled outside its source frame boundary");
    textureAnimationResources_=&resources;
    textureAnimationWorldFrames_=clock.worldTimeFrames;textureAnimationRealFrames_=clock.realTimeFrames;
}
EcstasyFrame::EcstasyFrame()=default;
void EcstasyFrame::CaptureEnvironment(EnvironmentMap* environment,ResourceRegistry& resources,
    std::int32_t applicationState,std::uint32_t renderFrameCounter,bool inGame)
{
    Require(phase_==Phase::Building,"Cannot replace environment owners in a sealed frame");
    inGameMaterials_=inGame;
    // PCL1 is the loaded imported-course light owner, not a per-model flag.
    // Preserve source Z directly in D32 for the entire PC-course frame.
    // Complementing it first compressed distant world faces next to 1.0.
    sourceDepthDirect_=inGame && resources.Lights().sourceTrackCarLighting;
    sourceTrackFog_=resources.Lights().sourceTrackFog;sourceTrackSkyFog_=resources.Lights().sourceTrackSkyFog;
    sourceViewFogEnabled_.fill(false);
    environment_=environment;environmentApplicationState_=applicationState;renderFrameCounter_=renderFrameCounter;
    environmentUpdated_=false;
    environmentCameraFaces_=environment ? environment->PendingCameraFaces():0u;
    // PAL112B28 downloads the actual CarSelectEnvMap descriptor into the
    // separate frontend texture slot used by AttachMicroCode10AF50/10B038.
    frontendEnvironmentTexture_=textureInfoForDescriptor(resources.SpecialTexture(8));
    specularFalloffTexture_=textureInfoForDescriptor(resources.SpecialTexture(6));
}
const float* EcstasyFrame::EnvironmentMatrix() const noexcept
{
    return environment_ ? environment_->BodyMatrix().data():nullptr;
}
void EcstasyFrame::ApplySourceCourseCarFog(std::size_t first,const CarCinematicScreen& view)
{
    Require(phase_==Phase::Building && first<=commands_.size(),"Car fog lost its building-frame range");
    if(!inGameMaterials_ || dashboardProjection_)return;
    const auto& fog=SourceTrackFog(false,view.id);if(fog[3]<=0.0f)return;
    for(std::size_t index=first;index<commands_.size();++index) {
        auto& draw=commands_[index];
        if(draw.view!=&view || draw.pcGlassMask || !draw.strip || draw.strip->pcTrack)continue;
        if(draw.kind==EcstasyDrawKind::SolidStrip || draw.kind==EcstasyDrawKind::SolidReflectionStrip ||
            draw.kind==EcstasyDrawKind::SolidSpecularStrip)draw.sourceCourseFog=fog;
    }
}

SceneLightContext EcstasyFrame::SetupWorldLightContext(ResourceRegistry& resources,const CarCinematicScreen& view) const
{
    // PAL107900..107AB0. Source+0x70 is a transient context allocation;
    // native values are copied into the same frame's immutable draw packets.
    Require(view.view,"World light context has no original camera");
    float identity[16];eIdentity(identity);
    float eye[3];
    for(std::size_t axis=0;axis<3;++axis)
        eye[axis]=view.view->current.eye[axis]-view.view->current.matrix[axis*4+2]*10.0f;
    eye[2]+=4.0f;
    auto context=SetupLightContext(resources.Lights(),identity,EnvironmentMatrix(),eye,view,environmentApplicationState_);
    const auto& sun=resources.Sun().Vector();
    const float position[4]={sun[0],sun[1],sun[2],0},zero[4]{},up[4]{0,0,1,0};
    float sunMatrix[16];carCinematicLookAt(sunMatrix,position,zero,up);
    // Source107A84..107A90 replaces lightPositions(+80), not the separate
    // environmentMatrix(+E0). The subsequent scale matrix is identity.
    eMulMatrix(context.lightPositions.data(),identity,sunMatrix);
    return context;
}

void EcstasyFrame::RenderTargetStrip(const std::vector<frontend::FlailerPolyVertex>& vertices,
    const EcstasyRenderTarget& source,const EcstasyRenderTarget& destination)
{
    Require(phase_==Phase::Building && vertices.size()>=4 && vertices.size()<=128 && vertices.size()%2==0 && source.enabled && destination.enabled &&
        source.id>=8 && source.id<=13 && destination.id==14,
        "Environment remap strip has no original source/destination target");
    EcstasyDrawCommand command;command.kind=EcstasyDrawKind::RenderTargetStrip;
    command.target=&destination;command.sampledTarget=&source;
    command.zWriteEnabled=false;command.rasterState={{0x01000100u,0,0,0}};
    StoreWorldStrip(command,vertices);
    environmentUpdated_=true;
}
EcstasyFrame::~EcstasyFrame()
{
    // A submitted buffer can still be read by the device. Destroying it is
    // a host lifetime error, never an implicit fake GPU completion.
    if (phase_==Phase::Submitted)std::terminate();
    Release();
}

std::int32_t EcstasyFrame::SetZWriteState(std::int32_t enabled)
{
    Require(phase_==Phase::Building,"Cannot change depth writes in a sealed graphics frame");
    // Complete PAL1033C8..1033D8 eSetZWriteState: return the old state and
    // store enabled!=0. Frame-local storage transports the original packet
    // state into deferred Vulkan commands, without a device-global override.
    const auto previous=static_cast<std::int32_t>(zWriteEnabled_);
    zWriteEnabled_=enabled!=0;
    return previous;
}

void EcstasyFrame::AppendSourceViewportClear(const CarCinematicScreen& view)
{
    Require(phase_==Phase::Building && inGameMaterials_ && view.id>0 && view.id<4 &&
        view.target && view.target->enabled && view.target->width>0 && view.target->height>0,
        "Source viewport clear has no live imported world view");
    AttachAlphaPolys();
    EcstasyDrawCommand command;command.kind=EcstasyDrawKind::SourceViewportClear;
    command.view=&view;command.target=view.target;command.zWriteEnabled=false;
    commands_.push_back(command);
}

void EcstasyFrame::PlaceSourceSkyBeforeDirectory(std::size_t first,std::size_t skyFirst,
    const CarCinematicScreen& view)
{
    Require(phase_==Phase::Building && first<=skyFirst && skyFirst<=commands_.size(),
        "Source sky has an invalid compartment/directory boundary");
    for(std::size_t index=skyFirst;index<commands_.size();++index) {
        const auto& command=commands_[index];
        Require(command.view==&view && command.strip && command.strip->pcTrack &&
            command.strip->pcTrack->sourceSky,"Source sky range contains a foreign draw packet");
    }
    const auto directory=std::find_if(commands_.begin()+static_cast<std::ptrdiff_t>(first),
        commands_.begin()+static_cast<std::ptrdiff_t>(skyFirst),[&](const auto& command) {
            return command.view==&view && command.strip && command.strip->pcTrack &&
                !command.strip->pcTrack->sourceSky && command.strip->pcTrack->sourceCompartment>=64;
        });
    std::rotate(directory,commands_.begin()+static_cast<std::ptrdiff_t>(skyFirst),commands_.end());
}

bool EcstasyFrame::SetDashboardProjection(bool enabled)
{
    Require(phase_==Phase::Building,"Cannot change dashboard projection in a sealed frame");
    const bool previous=dashboardProjection_;dashboardProjection_=enabled;return previous;
}

std::array<float,2> ecstasyNativeDepthRange(const float projection[16],std::int32_t format,bool sourceDepthDirect)
{
    const double maximum=format==0x31 ? 16777215.0:65535.0;
    const auto endpoint=[&](double clip) {
        const double divisor=projection[11]*clip+projection[15];
        Require(std::isfinite(divisor) && divisor!=0.0,"World depth lacks its captured projection");
        const double source=(projection[10]*clip+projection[14])/divisor;
        // Matrix products may round an exact endpoint a few native float
        // ulps outside its interval. Clip the numeric depth at the physical
        // attachment boundary, without quantizing it to a console integer.
        const double tolerance=maximum*std::numeric_limits<float>::epsilon()*8.0;
        Require(std::isfinite(source) && source>=-tolerance && source<=maximum+tolerance,
            "Native depth endpoint exceeds its target interval");
        const double normalized=std::clamp(source,0.0,maximum)/maximum;
        return static_cast<float>(sourceDepthDirect?normalized:1.0-normalized);
    };
    const std::array<float,2> result{{endpoint(-1.0),endpoint(1.0)}};
    Require(sourceDepthDirect?result[0]>=result[1]:result[0]<=result[1],"Native depth interval is reversed");
    return result;
}

void EcstasyFrame::AttachParticleGroup(const std::vector<EcstasyParticleQuad>& quads,
    const EditorMarkerTexture& descriptor,const CarCinematicScreen& view,float averageDepth)
{
    if(quads.empty())return;
    Require(phase_==Phase::Building && view.target && view.target->enabled &&
        view.target->width>0 && view.target->height>0 && view.matricesCalculated,
        "Particle group lacks its active view/target");
    const auto* texture=textureInfoForDescriptor(&descriptor);
    Require(texture && texture->pixels.Data(),"Particle group has no loaded texture owner");
    Require(std::isfinite(averageDepth),"Particle group depth is not finite");
    if(liveParticleGroups_==particleGroups_.size())
        particleGroups_.push_back(std::make_unique<std::vector<EcstasyParticleQuad>>());
    auto& owned=*particleGroups_[liveParticleGroups_];
    owned.assign(quads.begin(),quads.end());
    EcstasyDrawCommand command;command.kind=EcstasyDrawKind::ParticleGroup;
    command.particleGroup=&owned;command.texture=texture;command.view=&view;command.target=view.target;
    command.zWriteEnabled=zWriteEnabled_;command.depthSorted=texture->requiresDepthSort;
    command.sortDepth=averageDepth;command.alphaGroup=++nextAlphaGroup_;
    try {commands_.push_back(command);}catch(...) {owned.clear();throw;}
    ++liveParticleGroups_;
}

void EcstasyFrame::AddPolygon(const frontend::FlailerPoly& polygon,
    const EditorMarkerTexture& descriptor,const CarCinematicScreen& view,
    std::int32_t layer,float alphaScale,EcstasyUiPlacement placement)
{
    Require(phase_==Phase::Building,"Cannot append to a sealed graphics frame");
    Require(view.target && view.target->enabled && view.target->width>0 && view.target->height>0,
        "Flailer polygon has no active original render target");
    const auto* texture=textureInfoForDescriptor(&descriptor);
    Require(texture,"Flailer polygon texture pixels are not loaded: descriptor has no active texture owner");
    const auto* orderingTexture=texture;
    bool neutralTextureOperand=false;
    if(!texture->pixels.Data() || (texture->paletteBytes && !texture->palette.Data())) {
        // PAL19ECE0 retires the previous slideshow images while its next
        // bitmap remains visible with all four alpha values zero. The
        // retained descriptor can therefore legitimately have no CPU image.
        // Preserve this draw's alpha=0 write and original texture ordering:
        // for MODULATE and (Cs-Cd)*As+Cd with no Z write, sampled texels cannot
        // affect RGBA/depth. Borrow a live neutral operand only in that exact
        // PC transport case; a visible or otherwise different packet still
        // requires its requested image. This is not a source loading fallback.
        const auto* wire=descriptor.authoredRecord;
        if(texture->pack && wire && descriptor.authoredRecordSize>0x50 &&
            !texture->requiresDepthSort && wire[0x4e]==0 && wire[0x50]==0 &&
            polygon.rasterState[0]==0x01000100u && std::isfinite(alphaScale) &&
            std::all_of(polygon.vertices.begin(),polygon.vertices.end(),
                [](const frontend::FlailerPolyVertex& vertex){return (vertex.color>>24)==0;})) {
            auto* registry=texture->pack->CatalogueRoot().resourceRegistry;
            auto* neutral=registry ? textureInfoForDescriptor(registry->ResolveTexture(0x19006835u,false)):nullptr;
            if(neutral && neutral->pixels.Data() && (!neutral->paletteBytes || neutral->palette.Data()) &&
                neutral->descriptor && neutral->descriptor->authoredRecord &&
                neutral->descriptor->authoredRecordSize>0x4e &&
                !neutral->requiresDepthSort && neutral->descriptor->authoredRecord[0x4e]==0) {
                texture=neutral;neutralTextureOperand=true;
            }
        }
    }
    if(!texture->pixels.Data() || (texture->paletteBytes && !texture->palette.Data())) {
        // The registry lookup established the live owner. Do not inspect
        // an unregistered descriptor merely to enrich a failure message.
        std::ostringstream error;
        error<<"Flailer polygon texture pixels are not loaded: key=0x"<<std::hex<<texture->descriptor->key
            <<std::dec<<", pack="<<(texture->pack ? texture->pack->Name():"<none>")
            <<", pixel_bytes="<<texture->pixelBytes<<", palette_bytes="<<texture->paletteBytes
            <<", palette_loaded="<<(texture->palette.Data()!=nullptr)
            <<", pending_reads="<<(texture->pack && texture->pack->HasPendingReads());
        throw std::runtime_error(error.str());
    }
    // The original ePoly::Render10FE5C uses the texture's alpha-list lane
    // even for Flailer polygons. It suppresses that list in opaque-only
    // targets and stores layerDepth-MaxZ (or direct Z) as its sort key.
    if(texture->requiresDepthSort && view.target->opaqueOnly)return;
    EcstasyDrawCommand command;command.zWriteEnabled=neutralTextureOperand ? false:zWriteEnabled_;
    command.uiPlacement=placement;
    command.polygon=&polygon;command.texture=texture;command.view=&view;command.target=view.target;
    if(neutralTextureOperand)command.orderingTexture=orderingTexture;
    command.projection=CaptureScreenProjection(view);
    command.rasterState=polygon.rasterState;command.layer=layer;command.alphaScale=alphaScale;
    command.depthSorted=texture->requiresDepthSort;
    if(command.depthSorted) {
        command.sortDepth=polygon.vertices[0].position[2];
        if(polygon.rasterState[2]&255u) {
            static constexpr float depths[29]={10,11,12,13,14,15,16,17,18,19,20,21,22,23,24,25,
                5,6,7,8,5,4,3,2,1,1,2,3,4};
            const auto index=convertFloatToInt32(command.sortDepth);
            Require(index>=0 && index<29,"Flailer alpha key has no authored layer");
            command.sortDepth=depths[index]-(view.target->format==0x31 ? 16777215.0f:65535.0f);
        }
    }
    commands_.push_back(command);
}

void EcstasyFrame::AttachSolidPolys()
{
    Require(phase_==Phase::Building,"Cannot attach solid lists in a sealed graphics frame");
    const auto sourceTrack=[](const EcstasyDrawCommand& command) {
        return command.kind==EcstasyDrawKind::SourceViewportClear ||
            (command.kind==EcstasyDrawKind::SolidStrip && command.strip && command.strip->pcTrack);
    };
    if(std::any_of(commands_.begin()+static_cast<std::ptrdiff_t>(pendingAlphaBegin_),commands_.end(),sourceTrack)) {
        // PC RenderMethods and their viewport clear own their context order. The
        // PAL texture-chain permutation is not their source draw algorithm.
        // Keep each imported run at its native opaque-slot boundary while the
        // original routine sorts only ordinary PAL commands, unchanged.
        struct ImportedRun {std::size_t before{};std::vector<EcstasyDrawCommand> commands;};
        std::vector<ImportedRun> imported;
        std::vector<EcstasyDrawCommand> original;
        const auto start=pendingAlphaBegin_;std::size_t opaqueBefore=0;
        bool previousImported=false;
        for(auto index=start;index<commands_.size();++index) {
            auto& command=commands_[index];
            if(sourceTrack(command)) {
                if(!previousImported)imported.push_back({opaqueBefore,{}});
                // Source blending/depth state is retained by34032, rather
                // than borrowed from the base texture's PAL alpha bucket.
                command.depthSorted=false;
                imported.back().commands.push_back(std::move(command));
                previousImported=true;
            } else {
                if(!command.depthSorted)++opaqueBefore;
                original.push_back(std::move(command));previousImported=false;
            }
        }
        commands_.resize(start);
        commands_.insert(commands_.end(),std::make_move_iterator(original.begin()),std::make_move_iterator(original.end()));
        AttachSolidPolys(); // No imported commands remain in this invocation.
        Require(commands_.size()==start+opaqueBefore,"Imported source boundary lost an original opaque slot");
        std::vector<EcstasyDrawCommand> merged;std::size_t consumed=0;
        for(auto& run:imported) {
            Require(run.before>=consumed && run.before<=opaqueBefore,"Imported source run has an invalid native boundary");
            while(consumed<run.before)merged.push_back(std::move(commands_[start+consumed++]));
            merged.insert(merged.end(),std::make_move_iterator(run.commands.begin()),std::make_move_iterator(run.commands.end()));
        }
        while(consumed<opaqueBefore)merged.push_back(std::move(commands_[start+consumed++]));
        commands_.resize(start);
        commands_.insert(commands_.end(),std::make_move_iterator(merged.begin()),std::make_move_iterator(merged.end()));
        pendingAlphaBegin_=commands_.size();
        return;
    }
    // PAL10BB20 walks only the solid texture chains. The alpha arena/list
    // survives this call, including the two display calls1134A4/1135B8
    // between scenery/particles, environment remap and the later cars.
    const auto count=static_cast<std::size_t>(std::count_if(
        commands_.begin()+static_cast<std::ptrdiff_t>(pendingAlphaBegin_),commands_.end(),
        [](const EcstasyDrawCommand& command){return command.depthSorted;}));
    pendingAlphaCommands_.reserve(pendingAlphaCommands_.size()+count);
    auto output=pendingAlphaBegin_;
    for(auto index=pendingAlphaBegin_;index<commands_.size();++index) {
        if(commands_[index].depthSorted)pendingAlphaCommands_.push_back(std::move(commands_[index]));
        else {
            if(output!=index)commands_[output]=std::move(commands_[index]);
            ++output;
        }
    }
    commands_.resize(output);
    if(output==pendingAlphaBegin_)return;
    // AddTexturesSorted PAL109358..109488 groups the first-use texture
    // list into priorities0..7. Linked textures insert immediately after
    // their parent's first anchor when both priorities match; later siblings
    // therefore precede earlier siblings. A stable priority sort alone is
    // different. These local anchors expire with this source flush, exactly
    // as DeleteDownloadedTextures109488 clears TextureInfo+9C.
    // The source uses temporary packet/list storage. Bulk native scratch
    // avoids allocating one heap node for every texture and list link.
    // Overflow still uses the ordinary allocator; no packet is truncated.
    std::array<std::byte,65536> localStorage;
    std::pmr::monotonic_buffer_resource scratch(localStorage.data(),localStorage.size());
    struct TextureChain {
        const TextureInfo* texture{};
        const EcstasyRenderTarget* sampled{};
        std::array<std::size_t,15> first,last;
        TextureChain(const TextureInfo* image,const EcstasyRenderTarget* target)
            :texture(image),sampled(target)
        {
            first.fill(std::numeric_limits<std::size_t>::max());last=first;
        }
    };
    constexpr auto noCommand=std::numeric_limits<std::size_t>::max();
    // Each command has exactly one target. Link its position once rather
    // than rescanning every texture's full command list for all15 targets.
    // These indices are scratch only; original frame/texture owners survive
    // until the ordered command values have been moved back below.
    std::pmr::vector<std::size_t> next(output-pendingAlphaBegin_,noCommand,&scratch);
    std::pmr::vector<TextureChain> chains{&scratch};
    using ChainKey=std::pair<const TextureInfo*,const EcstasyRenderTarget*>;
    struct ChainHash {
        std::size_t operator()(const ChainKey& key) const noexcept {
            // A chain has either a source texture or an offscreen image.
            const auto address=key.first ? reinterpret_cast<std::uintptr_t>(key.first):
                reinterpret_cast<std::uintptr_t>(key.second);
            return (address>>4)^(address>>12)^(address>>20);
        }
    };
    std::pmr::unordered_map<ChainKey,std::size_t,ChainHash> active{&scratch};
    // Source strips and their material passes frequently keep the same
    // ordering texture. This lookup is local to this exact solid flush;
    // only an already-created chain index is reused, never its draw order.
    const TextureInfo* previousTexture=nullptr;
    const EcstasyRenderTarget* previousSampled=nullptr;
    std::size_t previousChain=noCommand;
    for(auto index=pendingAlphaBegin_;index<commands_.size();++index) {
        const auto& command=commands_[index];
        const auto* texture=command.orderingTexture ? command.orderingTexture:command.texture;
        const auto* sampled=texture ? nullptr:command.sampledTarget;
        Require((texture || sampled) && command.target && command.target->id>=0 && command.target->id<15,
            "Solid texture chain lost its original image or target");
        std::size_t chainIndex=previousChain;
        if(previousChain==noCommand || texture!=previousTexture || sampled!=previousSampled) {
            const auto key=std::make_pair(texture,sampled);
            auto found=active.find(key);
            if(found==active.end()) {
                found=active.emplace(key,chains.size()).first;
                chains.emplace_back(texture,sampled);
            }
            chainIndex=found->second;
            previousTexture=texture;previousSampled=sampled;previousChain=chainIndex;
        }
        auto& chain=chains[chainIndex];
        const auto target=static_cast<std::size_t>(command.target->id);
        if(chain.last[target]==noCommand)chain.first[target]=index;
        else next[chain.last[target]-pendingAlphaBegin_]=index;
        chain.last[target]=index;
    }
    std::array<std::pmr::list<std::size_t>,8> priorities{{
        std::pmr::list<std::size_t>{&scratch},std::pmr::list<std::size_t>{&scratch},
        std::pmr::list<std::size_t>{&scratch},std::pmr::list<std::size_t>{&scratch},
        std::pmr::list<std::size_t>{&scratch},std::pmr::list<std::size_t>{&scratch},
        std::pmr::list<std::size_t>{&scratch},std::pmr::list<std::size_t>{&scratch}}};
    struct Anchor {std::uint8_t bucket{};std::pmr::list<std::size_t>::iterator position;};
    std::pmr::map<const TextureInfo*,Anchor> anchors{&scratch};
    const auto priority=[](const TextureInfo& texture) {
        Require(texture.descriptor && texture.descriptor->authoredRecord &&
            texture.descriptor->authoredRecordSize>=164,"Solid chain lost its TextureInfo priority");
        const auto value=texture.descriptor->authoredRecord[0x29];
        Require(value<8,"Solid texture priority exceeds the original eight lists");
        return value;
    };
    for(std::size_t index=0;index<chains.size();++index) {
        const auto* texture=chains[index].texture;
        if(!texture) {
            // UpdateGifTags105F1C builds generated-target TextureInfos from
            // cleared storage: priority0 and a self-linked download owner.
            priorities[0].push_back(index);continue;
        }
        const auto value=priority(*texture);
        const auto* parent=texture->linkedTexture;
        Require(parent,"Solid texture lacks its canonical linked download owner");
        const auto anchor=anchors.find(parent);
        if(anchor!=anchors.end() && priority(*parent)==value)
            priorities[anchor->second.bucket].insert(std::next(anchor->second.position),index);
        else {
            priorities[value].push_back(index);
            anchors[parent]={value,std::prev(priorities[value].end())};
        }
    }
    // Keep the source chain walk, but carry only source indices through
    // the permutation. Copying every large captured lighting/transform
    // value to a second command buffer and back is unnecessary. A cycle
    // moves each nonidentity command once plus one temporary per cycle.
    // No command or borrower can outlive this exact source flush.
    std::pmr::vector<std::size_t> order{&scratch};
    order.reserve(output-pendingAlphaBegin_);
    for(const auto& bucket:priorities)for(const auto chain:bucket) {
        // AttachSolidPolys10BC40..10BCC0 walks all15 target chains for
        // each texture. Material's base/specular/reflection packets remain
        // together inside their actual parent chain and original target.
        for(const auto first:chains[chain].first)
            for(auto index=first;index!=noCommand;index=next[index-pendingAlphaBegin_])
                order.push_back(index-pendingAlphaBegin_);
    }
    Require(order.size()==output-pendingAlphaBegin_,"Native solid command order lost a source command");
    static_assert(std::is_nothrow_move_constructible<EcstasyDrawCommand>::value &&
        std::is_nothrow_move_assignable<EcstasyDrawCommand>::value,
        "In-place native command ordering requires nonthrowing value moves");
    for(std::size_t start=0;start<order.size();++start) {
        if(order[start]==start)continue;
        auto saved=std::move(commands_[pendingAlphaBegin_+start]);
        auto destination=start;
        while(order[destination]!=start) {
            const auto source=order[destination];
            commands_[pendingAlphaBegin_+destination]=std::move(commands_[pendingAlphaBegin_+source]);
            order[destination]=destination;destination=source;
        }
        commands_[pendingAlphaBegin_+destination]=std::move(saved);
        order[destination]=destination;
    }
    pendingAlphaBegin_=output;
}

void EcstasyFrame::RenderScreenPolygon(const frontend::FlailerPoly& polygon,
    const TextureInfo* texture,const CarCinematicScreen& view)
{
    // PAL10FA68..10FF88. This value transport is the direct-Z ePoly path
    // used by Sun; its texture still owns the original TEST/ZBUF context.
    if(!texture)return;
    Require(phase_==Phase::Building && view.target && view.target->enabled &&
        view.matricesCalculated && texture->pixels.Data(),"Screen polygon lost its loaded texture or view");
    if(texture->requiresDepthSort && view.target->opaqueOnly)return;
    auto owned=std::make_unique<frontend::FlailerPoly>(polygon);
    if(owned->rasterState[1]&0x00ff0000u)owned->rasterState[1]&=~0xff000000u;
    EcstasyDrawCommand command;command.kind=EcstasyDrawKind::ScreenPolygon;
    command.polygon=owned.get();command.texture=texture;command.view=&view;command.target=view.target;
    command.rasterState=owned->rasterState;command.zWriteEnabled=zWriteEnabled_;
    command.depthSorted=texture->requiresDepthSort;command.sortDepth=polygon.vertices[0].position[2];
    command.projection=CaptureScreenProjection(view);
    worldPolygons_.push_back(std::move(owned));
    try {commands_.push_back(command);}catch(...) {worldPolygons_.pop_back();throw;}
}

void EcstasyFrame::TransferZBufferRect(std::shared_ptr<SunDepthSamples> destination,
    const CarCinematicScreen& view,std::int32_t x,std::int32_t y,std::int32_t width,std::int32_t height,
    float nativeSampleScale,const std::array<std::int32_t,4>* sampleBounds)
{
    // PAL111C58 creates an active-stage request. The native device retains
    // its original deferred lifetime and reads actual preceding GPU depth.
    Require(phase_==Phase::Building && destination && view.target && view.target->enabled &&
        view.target->id>=0 && view.target->id<7 && view.matricesCalculated &&
        x>=0 && y>=0 && width>0 && height>0 &&
        std::isfinite(nativeSampleScale) && nativeSampleScale>0.0f &&
        (static_cast<double>(x)+width)*nativeSampleScale<=view.target->width &&
        (static_cast<double>(y)+height)*nativeSampleScale<=view.target->height &&
        static_cast<std::size_t>(width)*static_cast<std::size_t>(height)<=destination->values.size(),
        "Source depth transfer has no retained destination or valid main-target rectangle");
    EcstasyDepthTransfer request;request.destination=std::move(destination);
    request.x=x;request.y=y;request.width=width;request.height=height;
    request.targetWidth=view.target->width;request.targetHeight=view.target->height;
    request.targetLeft=view.target->left;request.targetTop=view.target->top;
    request.nativeSampleScale=nativeSampleScale;
    request.sampleBounds=sampleBounds ? *sampleBounds:request.destination->bounds;
    request.maximumDepth=view.target->format==0x31 ? 16777215u:65535u;
    request.sourceDepthDirect=sourceDepthDirect_;
    std::copy(view.matrices.clipToScreen,view.matrices.clipToScreen+16,request.clipToScreen.begin());
    depthTransfers_.push_back(request);
}

void EcstasyFrame::AttachAlphaPolys()
{
    Require(phase_==Phase::Building,"Cannot attach alpha lists in a sealed graphics frame");
    // Finish any still-unattached native solid packets before the original
    // alpha list. Explicit earlier solid boundaries have already consumed
    // their ranges, so this never reorders across a source stage.
    AttachSolidPolys();
    // Earlier solid-only boundaries may have retained alpha packets. Insert
    // them before newer pending packets to preserve source insertion order,
    // including equal-key and grouped material-pass tie behavior below.
    if(!pendingAlphaCommands_.empty()) {
        commands_.insert(commands_.begin()+static_cast<std::ptrdiff_t>(pendingAlphaBegin_),
            std::make_move_iterator(pendingAlphaCommands_.begin()),
            std::make_move_iterator(pendingAlphaCommands_.end()));
        pendingAlphaCommands_.clear();
    }
    // PAL10B838 flushes one list per target after the solid lists. Its
    // SortAlphaKeys1055B0/RadixSortAlphaKeys1051D8 use integer float keys:
    // priority0..7, then far-to-near; the final reverse walk reverses equal
    // positive keys, while the signed radix pass retains negative ties.
    // Work only since the last source flush. Sky, world, mirror and HUD must
    // never enter one frame-wide ordering operation.
    struct Packet {
        std::size_t begin{},end{};
        std::int32_t target{};
        std::uint32_t priority{},key{},bits{};
    };
    std::array<std::byte,16384> localStorage;
    std::pmr::monotonic_buffer_resource scratch(localStorage.data(),localStorage.size());
    std::pmr::vector<Packet> alpha{&scratch};
    alpha.reserve(commands_.size()-pendingAlphaBegin_);
    for(auto index=pendingAlphaBegin_;index<commands_.size();++index) {
        const auto& command=commands_[index];
        if(!command.depthSorted)continue;
        const auto* texture=command.orderingTexture ? command.orderingTexture:command.texture;
        Require(texture && texture->descriptor && command.target &&
            texture->descriptor->authoredRecord && texture->descriptor->authoredRecordSize>0x29,
            "Alpha packet lost its actual texture priority or target");
        Packet packet;packet.begin=index;packet.end=index+1;packet.target=command.target->id;
        const auto priority=texture->descriptor->authoredRecord[0x29];
        packet.priority=priority<8 ? priority:7;
        std::memcpy(&packet.bits,&command.sortDepth,sizeof(packet.bits));
        packet.key=(packet.bits&0x80000000u) ? ~packet.bits:packet.bits^0x80000000u;
        if(command.alphaGroup) {
            while(packet.end<commands_.size() && commands_[packet.end].alphaGroup==command.alphaGroup) {
                const auto& member=commands_[packet.end];
                const auto* memberTexture=member.orderingTexture ? member.orderingTexture:member.texture;
                Require(member.depthSorted && memberTexture==texture && member.target==command.target,
                    "Alpha group no longer represents one original direct packet");
                ++packet.end;
            }
            index=packet.end-1;
        }
        alpha.push_back(packet);
    }
    if(!alpha.empty()) {
        std::sort(alpha.begin(),alpha.end(),[](const Packet& a,const Packet& b) {
            if(a.target!=b.target)return a.target<b.target;
            if(a.priority!=b.priority)return a.priority<b.priority;
            if(a.key!=b.key)return a.key>b.key;
            return (a.bits&0x80000000u) ? a.begin<b.begin:a.begin>b.begin;
        });
        auto& ordered=orderingScratch_;
        struct ClearScratch {std::vector<EcstasyDrawCommand>& value;~ClearScratch(){value.clear();}} clear{ordered};
        ordered.clear();
        ordered.reserve(commands_.size()-pendingAlphaBegin_);
        for(auto index=pendingAlphaBegin_;index<commands_.size();++index)
            if(!commands_[index].depthSorted)ordered.push_back(std::move(commands_[index]));
        for(const auto& packet:alpha)
            for(auto index=packet.begin;index<packet.end;++index)
                ordered.push_back(std::move(commands_[index]));
        std::move(ordered.begin(),ordered.end(),commands_.begin()+static_cast<std::ptrdiff_t>(pendingAlphaBegin_));
    }
    pendingAlphaBegin_=commands_.size();
}

void EcstasyFrame::OverlayRVMImages(const CarCinematicServices& views,ResourceRegistry& resources)
{
    // PAL10EC70..10EDC8 (exclusive). Both textures belong to the canonical special-texture
    // pair refreshed by the resource owner. The source writes mask byte4F
    // before checking view3, then draws the two authored ALPHA materials.
    const auto* info=resources.RearViewTexture(0);
    const auto* mask=resources.RearViewTexture(1);
    if(!info || !mask)return;
    auto* maskTexture=textureInfoForDescriptor(mask);
    Require(maskTexture && maskTexture->pack,"Rear-view mask has no retained texture pack");
    maskTexture->pack->SetDescriptorByte4F(maskTexture->descriptor,1);
    const auto& rear=views.screens[3];
    if(!rear.enabled)return;
    Require(rear.target,"Rear-view overlay lost its actual target");
    if(!rear.target->enabled)return;
    Require(phase_==Phase::Building && rear.matricesCalculated && rear.target->id==7 &&
        rear.target->width==256 && rear.target->height==64,
        "Rear-view overlay lacks its original calculated view and target");
    const float maximum=rear.target->format==0x31 ? 16777215.0f:65535.0f;
    const float positions[4][2]={{1,-14},{257,-14},{257,76},{1,76}};
    const float coordinates[4][2]={{1,0},{0,0},{0,1},{1,1}};
    for(const auto* descriptor:{info,mask}) {
        const auto* texture=textureInfoForDescriptor(descriptor);
        Require(texture && texture->pixels.Data(),"Rear-view overlay texture pixels are not loaded");
        auto polygon=std::make_unique<frontend::FlailerPoly>();
        polygon->rasterState={{0x01000100u,0x80u,0,0}};
        for(std::size_t index=0;index<4;++index) {
            auto& vertex=polygon->vertices[index];
            vertex.position={{positions[index][0],positions[index][1],maximum,0}};
            vertex.textureCoordinate={{coordinates[index][0],coordinates[index][1],1}};
            vertex.color=0x80808080u;
        }
        EcstasyDrawCommand command;command.kind=EcstasyDrawKind::MirrorOverlayPolygon;
        command.polygon=polygon.get();command.texture=texture;command.view=&rear;command.target=rear.target;
        command.projection=CaptureScreenProjection(rear);
        command.rasterState=polygon->rasterState;command.zWriteEnabled=zWriteEnabled_;
        command.depthSorted=texture->requiresDepthSort;command.sortDepth=maximum;
        worldPolygons_.push_back(std::move(polygon));
        try {commands_.push_back(command);}catch(...) {worldPolygons_.pop_back();throw;}
    }
}

std::array<float,4> ecstasyNativeUiViewport(EcstasyUiPlacement placement,
    const std::array<float,4>& viewport)
{
    if (placement==EcstasyUiPlacement::OriginalCanvas ||
        placement==EcstasyUiPlacement::CoverCanvas || placement==EcstasyUiPlacement::FitImage) return viewport;
    const auto [left,top,width,height]=viewport;
    Require(std::isfinite(width) && std::isfinite(height) && width>0.0f && height>0.0f,
        "Native UI canvas has no finite viewport");

    const float scale=std::min(width/640.0f,height/480.0f);
    const float fittedWidth=std::min(width,640.0f*scale);
    const float fittedHeight=std::min(height,480.0f*scale);
    const float extraWidth=width-fittedWidth;
    float fittedLeft=left;
    if (placement==EcstasyUiPlacement::HudRight) fittedLeft+=extraWidth;
    if (placement==EcstasyUiPlacement::CenteredCanvas) fittedLeft+=extraWidth*0.5f;
    return {fittedLeft,top+(height-fittedHeight)*0.5f,fittedWidth,fittedHeight};
}

// The physical rear attachments grow to native pixel density. DisplayRVMs
// keeps the PAL source rectangle and Gather positions it in the HUD viewport.
EcstasyNativeMirrorPresentation ecstasyNativeMirrorPresentation(
    std::uint32_t targetWidth,std::uint32_t targetHeight,
    std::uint32_t sourceWidth,std::uint32_t sourceHeight,
    std::uint32_t physicalWidth,std::uint32_t physicalHeight,
    std::uint32_t maximumImageDimension)
{
    Require(targetWidth && targetHeight && sourceWidth==512u &&
        (sourceHeight==448u || sourceHeight==512u) && physicalWidth &&
        physicalHeight && maximumImageDimension>=256u,
        "Native mirror presentation lost its valid PAL canvas or physical target");
    // Source DisplayRVMs has the *opposite* U coordinates and 160..352
    // coordinates in a 512-wide logical display. The Vulkan rearSample
    // shader already maps that original canvas to the PC output viewport;
    // scaling these CPU vertices again would clip the mirror at 1080p.
    // Keep the PAL polygon precisely as authored. Increase only target7's
    // physical raster (never the source camera's logical 256x64).
    const auto captureScale=std::max(1.0,std::min(
        std::max(static_cast<double>(physicalWidth)/sourceWidth,
                 static_cast<double>(physicalHeight)/sourceHeight),
        static_cast<double>(maximumImageDimension)/256.0));
    EcstasyNativeMirrorPresentation result{};
    result.left=160.0f;result.top=20.0f;
    result.right=352.0f;result.bottom=84.0f;
    result.rasterWidth=static_cast<std::uint32_t>(std::min<double>(maximumImageDimension,
        std::ceil(256.0*captureScale)));
    result.rasterHeight=static_cast<std::uint32_t>(std::min<double>(maximumImageDimension,
        std::ceil(64.0*captureScale)));
    return result;
}

EcstasyNativeMirrorScissor ecstasyNativeMirrorScissor(
    double viewportX,double viewportY,double viewportWidth,double viewportHeight,
    std::uint32_t sourceWidth,std::uint32_t sourceHeight,
    std::uint32_t outputWidth,std::uint32_t outputHeight,
    double translationX,double translationY)
{
    Require(sourceWidth==512u && (sourceHeight==448u || sourceHeight==512u) &&
        outputWidth && outputHeight && std::isfinite(viewportX) &&
        std::isfinite(viewportY) && std::isfinite(viewportWidth) &&
        std::isfinite(viewportHeight) && viewportWidth>0 && viewportHeight>0 &&
        std::isfinite(translationX) && std::isfinite(translationY),
        "Rear-view native scissor has no valid original canvas or viewport");
    // Vulkan's rectangle is [left,right) / [top,bottom). Round for pixel
    // centres, not downwards across the author's frame/mask boundary.
    const auto integer=[&](double value,std::uint32_t limit) {
        return static_cast<std::int32_t>(std::ceil(std::clamp(value-0.5,0.0,
            static_cast<double>(std::min<std::uint32_t>(limit,0x7fffffffu)))));
    };
    return {
        integer(viewportX+viewportWidth*160.0/sourceWidth+translationX,outputWidth),
        integer(viewportY+viewportHeight*20.0/sourceHeight+translationY,outputHeight),
        integer(viewportX+viewportWidth*352.0/sourceWidth+translationX,outputWidth),
        integer(viewportY+viewportHeight*84.0/sourceHeight+translationY,outputHeight)
    };
}

float ecstasyNativeMirrorMaskedSampleU(float originalU) noexcept
{
    // PAL OverlayRVMImages uses 1..257 on the 256-wide offscreen target.
    // Source x<1 is *camera only*, never overwritten by RVM/RVM_MASK. The
    // later DisplayRVMs reverses U, exposing precisely this column on the
    // right edge. The authentic RVM_MASK has a second dotted/transparent
    // edge column at x=1, but its next column x=2 is opaque in the glass
    // interior. Two source pixels plus a half-texel inset avoids both the
    // uncovered camera-only lane and bilinear bleed of the dotted border.
    constexpr float safeSourceU=2.5f/256.0f;
    return safeSourceU+(1.0f-safeSourceU)*originalU;
}

std::int32_t ecstasyNativeMirrorCompositeAlphaTest() noexcept
{
    // The real RVM_MASK is paletted PSMT8 with transparent outside pixels;
    // the source target7 alpha contains its shape. Drop only low-alpha edge
    // leakage before native bilinear composition. No shader replacement.
    return 2; // Existing GPU TEST alpha >48/128; PAL data remains unchanged.
}

void EcstasyFrame::DisplayRVMs(const CarCinematicServices& views,const CarCinematicScreen& destination)
{
    // Complete released source selection and polygon inputs10EDC8..10EEEC.
    // The original loop visits view3 only and tests both enabled owners.
    const auto& rear=views.screens[3];
    if(!rear.enabled)return;
    Require(rear.target,"Rear-view screen lost its actual render target");
    if(!rear.target->enabled)return;
    Require(phase_==Phase::Building && destination.target && destination.target->enabled &&
        destination.matricesCalculated && rear.target!=destination.target &&
        rear.target->id==7 && rear.target->width==256 && rear.target->height==64 &&
        sourceDisplayExtent_[0]==512 && (sourceDisplayExtent_[1]==448 || sourceDisplayExtent_[1]==512),
        "Rear-view composition lacks its original source/destination target or captured display extent");
    auto polygon=std::make_unique<frontend::FlailerPoly>();
    // Original ePoly constructor: neutral128-unit color and source alpha
    // equation. DisplayRVMs alone clears ScaleCoordinates (byte97).
    polygon->rasterState={{0x01000100u,0x00000080u,0,0}};
    const float maximum=destination.target->format==0x31 ? 16777215.0f:65535.0f;
    // Keep PAL 160..352 / 20..84 exactly. Native target7 scaling is
    // performed once during Vulkan target allocation / viewport projection,
    // never in this original 10EDC8..10EEEC scene composition function.
    const float positions[4][2]={{160,20},{352,20},{352,84},{160,84}};
    const float coordinates[4][2]={{1,0},{0,0},{0,1},{1,1}};
    for(std::size_t index=0;index<4;++index) {
        auto& vertex=polygon->vertices[index];
        vertex.position={{positions[index][0],positions[index][1],maximum,0}};
        vertex.textureCoordinate={{coordinates[index][0],coordinates[index][1],1}};
        vertex.color=0x80808080u;
    }
    EcstasyDrawCommand command;command.kind=EcstasyDrawKind::RenderTargetPolygon;
    command.polygon=polygon.get();command.view=&destination;command.target=destination.target;
    command.projection=CaptureScreenProjection(destination);
    command.sampledTarget=rear.target;command.zWriteEnabled=zWriteEnabled_;
    command.rasterState=polygon->rasterState;
    worldPolygons_.push_back(std::move(polygon));
    try {commands_.push_back(command);}catch(...) {worldPolygons_.pop_back();throw;}
}

static std::array<hp2::frontend::FlailerPoly,4> radialBlurPolygons(
    const EcstasyRenderTarget& target,uint8_t inner,uint8_t outer)
{
    const float left=static_cast<float>(target.left),top=static_cast<float>(target.top);
    const float right=static_cast<float>(target.left+target.width);
    const float bottom=static_cast<float>(target.top+target.height);
    // Source signed integer midpoint before conversion to float.
    const float middleX=static_cast<float>(target.left+target.width/2);
    const float middleY=static_cast<float>(target.top+target.height/2);
    const float z=target.format==0x31 ? 16777215.0f : 65535.0f;
    const float coordinates[4][2]={{0,0},{1,0},{1,1},{0,1}};
    std::array<hp2::frontend::FlailerPoly,4> output{};
    hp2::frontend::FlailerPoly p;
    // byte90..93 = 0,0,0,1; byte94..97 = 128,0,1,0.
    // (Cs-Cs)*As + Cd writes mask alpha while preserving RGB.
    p.rasterState={{0x01000000u,0x00010080u,0,0}};
    const float positions[4][2]={{left,top},{middleX,top},{middleX,middleY},{left,middleY}};
    for(size_t i=0;i<4;++i) {
        p.vertices[i].position={{positions[i][0],positions[i][1],z,0}};
        p.vertices[i].textureCoordinate={{coordinates[i][0],coordinates[i][1],1}};
        p.vertices[i].color=0x00808080u|(uint32_t(i==2?inner:outer)<<24);
    }
    output[0]=p;
    p.vertices[0].position[0]=p.vertices[3].position[0]=right;output[1]=p;
    p.vertices[0].position[1]=p.vertices[1].position[1]=bottom;output[2]=p;
    p.vertices[0].position[0]=p.vertices[3].position[0]=left;output[3]=p;
    return output;
}

EcstasyNativeFeedbackRegion ecstasyNativeFeedbackRegion(const EcstasyRenderTarget& target,
    std::uint32_t width,std::uint32_t height,std::uint32_t logicalWidth,std::uint32_t logicalHeight,
    const std::array<double,2>& translation)
{
    Require(width && height && logicalWidth && logicalHeight && target.width>0 && target.height>0 &&
        width<=static_cast<std::uint32_t>(std::numeric_limits<std::int32_t>::max()) &&
        height<=static_cast<std::uint32_t>(std::numeric_limits<std::int32_t>::max()),
        "Colour feedback lost its native or logical raster extent");
    const double sx=static_cast<double>(width)/logicalWidth,sy=static_cast<double>(height)/logicalHeight;
    const double spanX=target.width*sx,spanY=target.height*sy;
    const double x=target.left*sx+translation[0]*width,y=target.top*sy+translation[1]*height;
    Require(std::isfinite(x) && std::isfinite(y),"Colour feedback display translation is nonfinite");
    const double left=std::clamp(x,0.0,static_cast<double>(width));
    const double top=std::clamp(y,0.0,static_cast<double>(height));
    const double right=std::clamp(x+spanX,0.0,static_cast<double>(width));
    const double bottom=std::clamp(y+spanY,0.0,static_cast<double>(height));
    EcstasyNativeFeedbackRegion result;
    if(right<=left || bottom<=top)return result;
    result.viewport={{static_cast<float>(left),static_cast<float>(top),
        static_cast<float>(right-left),static_cast<float>(bottom-top)}};
    const auto l=static_cast<std::int32_t>(std::floor(left)),t=static_cast<std::int32_t>(std::floor(top));
    result.scissor={{l,t,static_cast<std::int32_t>(std::ceil(right))-l,static_cast<std::int32_t>(std::ceil(bottom))-t}};
    result.textureRectangle={{static_cast<float>((left-x)/spanX),static_cast<float>((top-y)/spanY),
        static_cast<float>((right-x)/spanX),static_cast<float>((bottom-y)/spanY)}};
    return result;
}

void EcstasyFrame::DisplayFilter(const CarCinematicServices& views,ResourceRegistry& resources)
{
    Require(phase_==Phase::Building,"Screen filter belongs to the current display frame");
    if(!nativeRenderPolicy.screenFilters[0].enabled && !nativeRenderPolicy.screenFilters[1].enabled)return;
    AttachAlphaPolys();
    const auto* descriptor=resources.SpecialTexture(3); // PAL103F1C/24: FilterGrey02C8711C.
    // PAL10F700/704 explicitly permits this optional development resource
    // to be absent. Retain that null gate; never manufacture a substitute.
    if(!descriptor)return;
    const auto* texture=textureInfoForDescriptor(descriptor);
    Require(texture && texture->pixels.Data(),"Screen filter lost its released FilterGrey resource");
    const auto group=++nextFeedbackGroup_;
    Require(group!=0,"Native colour-feedback group count overflowed");
    for(std::size_t index=1;index<3;++index) {
        const auto& view=views.screens[index];const auto& filter=nativeRenderPolicy.screenFilters[index-1];
        if(!filter.enabled || !view.target || !view.target->enabled)continue;
        // The released mode6/7 leaves select this exact destination equation
        // and TFX0. Reject a different descriptor rather than substituting it.
        Require(filter.blend==std::array<std::uint8_t,4>{{1,0,2,1}} && filter.textureFunction==0,
            "Screen filter has an unsupported original destination equation");
        EcstasyDrawCommand command;command.kind=EcstasyDrawKind::DestinationFilterPass;
        command.view=&view;command.target=view.target;command.texture=texture;
        command.screenFilter=filter;command.feedbackGroup=group;command.zWriteEnabled=false;
        commands_.push_back(command);
    }
    pendingAlphaBegin_=commands_.size();
}

void EcstasyFrame::DisplayRadialBlur(const CarCinematicServices& views)
{
    Require(phase_==Phase::Building,"Radial blur belongs to the current display frame");
    if(!views.radialBlur)return;
    for(std::size_t index=1;index<3;++index) {
        const auto& view=views.screens[index];
        if(!view.enabled || !view.radialBlurTexture || !view.target || !view.target->enabled)continue;
        Require(view.matricesCalculated && view.radialBlurTexture->pixels.Data(),
            "Radial blur lost its authored texture or calculated view");
        const auto polygons=radialBlurPolygons(*view.target,views.radialBlur->firstAmount[index-1],
            views.radialBlur->secondAmount[index-1]);
        for(const auto& polygon:polygons) {
            auto owned=std::make_unique<frontend::FlailerPoly>(polygon);
            EcstasyDrawCommand command;command.kind=EcstasyDrawKind::ScreenFilterPolygon;
            command.polygon=owned.get();command.texture=view.radialBlurTexture;
            command.view=&view;command.target=view.target;command.rasterState=polygon.rasterState;
            command.zWriteEnabled=zWriteEnabled_;
            command.projection=CaptureScreenProjection(view);
            worldPolygons_.push_back(std::move(owned));
            try {commands_.push_back(command);}catch(...) {worldPolygons_.pop_back();throw;}
        }
        AttachSolidPolys(); // PAL10F4A0 calls10BB20: mask solid chain only.
    }
}

void EcstasyFrame::DisplayBlendPrevious(const CarCinematicServices& views)
{
    Require(phase_==Phase::Building,"History blend belongs to the current display frame");
    const auto* previous=views.screens[0].target;
    if(!previous || !previous->enabled)return;
    for(std::size_t index=1;index<4;++index) {
        const auto& view=views.screens[index];
        if(!view.enabled || !view.radialBlurTexture || !view.target || !view.target->enabled)continue;
        Require(view.matricesCalculated && previous->width>0 && previous->height>0,
            "History blend lacks its display projection");
        const auto& target=*view.target;
        auto polygon=std::make_unique<frontend::FlailerPoly>();
        polygon->rasterState={{0x01010100u,0x00010080u,0,0}};
        const float left=static_cast<float>(target.left),top=static_cast<float>(target.top);
        const float right=left+static_cast<float>(target.width),bottom=top+static_cast<float>(target.height);
        const float maximum=target.format==0x31 ? 16777215.0f:65535.0f;
        const float positions[4][2]={{left,top},{right,top},{right,bottom},{left,bottom}};
        // History stores the full native display. Both ends of each view
        // belong to that same coordinate space, including the split offset.
        const float u0=(left-previous->left)/previous->width;
        const float v0=(top-previous->top)/previous->height;
        const float u1=(right-previous->left)/previous->width;
        const float v1=(bottom-previous->top)/previous->height;
        const float coordinates[4][2]={{u0,v0},{u1,v0},{u1,v1},{u0,v1}};
        for(std::size_t vertex=0;vertex<4;++vertex) {
            polygon->vertices[vertex].position={{positions[vertex][0],positions[vertex][1],maximum,0}};
            polygon->vertices[vertex].textureCoordinate={{coordinates[vertex][0],coordinates[vertex][1],1}};
            polygon->vertices[vertex].color=0x80808080u;
        }
        EcstasyDrawCommand command;command.kind=EcstasyDrawKind::ScreenFilterPolygon;
        command.polygon=polygon.get();command.view=&view;command.target=view.target;
        command.sampledTarget=previous;command.sampledPreviousFrame=true;
        command.zWriteEnabled=zWriteEnabled_;command.rasterState=polygon->rasterState;
        command.projection=CaptureScreenProjection(view);
        worldPolygons_.push_back(std::move(polygon));
        try {commands_.push_back(command);}catch(...) {worldPolygons_.pop_back();throw;}
        AttachSolidPolys(); // PAL10F670 calls10BB20: history solid chain only.
    }
}

namespace {
std::size_t CaptureMaterialProjectionMode(const TextureInfo& texture)
{
    // PAL AttachSolidPolys10BC0C/10BC54..10BC78 and
    // AttachAlphaPolys10B9D8..10BA04 select the target's +8C/+90/+94
    // projection with the texture's byte75. This is independent of alpha
    // sorting and Z-write. The authored shadow/road/lava overlays use1.
    // Capture it with the issuing view: sky, world and auxiliary targets
    // may recalculate these same matrices before the native draw is gathered.
    if(!texture.descriptor || !texture.descriptor->authoredRecord || texture.descriptor->authoredRecordSize<164)
        throw std::runtime_error("World material lost its original projection selector");
    const auto mode=texture.descriptor->authoredRecord[0x75];
    return mode==1 || mode==2?mode:0;
}
}

void EcstasyFrame::RenderPolygon3D(const frontend::FlailerPoly& polygon,
    const TextureInfo* texture,const float localToWorld[16],const CarCinematicScreen& view)
{
    // PAL10FF88..110238. The final release uses the fixed0x200 draw flag;
    // beta's descriptor4F-dependent flag is absent from the release body.
    if (!texture)return;
    Require(phase_==Phase::Building,"Cannot append to a sealed graphics frame");
    Require(localToWorld && view.target && view.target->enabled &&
        view.target->width>0 && view.target->height>0 && texture->pixels.Data(),
        "World polygon lacks its actual target, matrix or loaded texture");
    auto owned=std::make_unique<frontend::FlailerPoly>(polygon);
    EcstasyDrawCommand command;command.zWriteEnabled=zWriteEnabled_;
    command.kind=EcstasyDrawKind::WorldPolygon;command.polygon=owned.get();
    command.textureQScale=view.pixelScale;
    const auto projection=CaptureMaterialProjectionMode(*texture);
    command.texture=texture;command.view=&view;command.target=view.target;
    command.transform=CaptureTransform(localToWorld,view);
    command.projection=&command.transform->projections[projection];
    command.rasterState=polygon.rasterState;command.drawFlags=0x200u;
    command.vertexOrder={0,1,3,2};command.depthSorted=texture->requiresDepthSort;
    if (command.depthSorted) {
        // Exact source alpha-sort key: vertex0 is transformed by worldToView
        // alone. Applying localToWorld here would change the original key.
        float depth[4];eMulVector3(depth,view.matrices.worldToView,polygon.vertices[0].position.data());
        command.sortDepth=depth[2];
    }
    worldPolygons_.push_back(std::move(owned));
    try {commands_.push_back(command);}catch (...) {worldPolygons_.pop_back();throw;}
}

void EcstasyFrame::StoreWorldStrip(EcstasyDrawCommand& command,
    const std::vector<frontend::FlailerPolyVertex>& vertices)
{
    // Shadows and other immediate strips are recreated every scene capture.
    // Keep their CPU storage across frames, with stable addresses until
    // the renderer completes or cancels the sealed frame.
    if(liveWorldStrips_==worldStrips_.size())
        worldStrips_.push_back(std::make_unique<std::vector<frontend::FlailerPolyVertex>>());
    auto& owned=*worldStrips_[liveWorldStrips_];
    owned.assign(vertices.begin(),vertices.end());
    command.worldStrip=&owned;
    try {commands_.push_back(command);}catch(...) {owned.clear();throw;}
    ++liveWorldStrips_;
}

void EcstasyFrame::RenderWorldStrip(const std::vector<frontend::FlailerPolyVertex>& vertices,
    const TextureInfo& texture,const float localToWorld[16],const CarCinematicScreen& view)
{
    Require(phase_==Phase::Building,"Cannot append world strip to a sealed graphics frame");
    Require(localToWorld && view.target && view.target->enabled && view.matricesCalculated &&
        texture.pixels.Data(),"World strip lacks its source target, matrix or texture");
    // PAL1222B8 emits up to2*(64+1) vertices for a convex car-shadow border.
    Require(vertices.size()>=3 && vertices.size()<=130,"World strip exceeds its original immediate extent");
    EcstasyDrawCommand command;command.kind=EcstasyDrawKind::WorldStrip;
    command.textureQScale=view.pixelScale;
    const auto projection=CaptureMaterialProjectionMode(texture);
    command.texture=&texture;command.view=&view;command.target=view.target;
    command.zWriteEnabled=zWriteEnabled_;command.drawFlags=0x200u;
    command.transform=CaptureTransform(localToWorld,view);
    command.projection=&command.transform->projections[projection];
    command.depthSorted=texture.requiresDepthSort;
    if(command.depthSorted) {
        float depth[4];eMulVector3(depth,view.matrices.worldToView,vertices.front().position.data());
        command.sortDepth=depth[2];
    }
    StoreWorldStrip(command,vertices);
}

struct EcstasyFrame::StripCaptureState {
    // Constructed once on the issuing thread, before workers observe it.
    EcstasyDrawCommand command;
    Phase phase{};
    bool dashboardProjection{},inGameMaterials{},environmentUpdated{};
    const TextureInfo* frontendEnvironmentTexture{};
    const TextureInfo* specularFalloffTexture{};
    const EnvironmentMap* environment{};
    std::int32_t environmentApplicationState{};
    std::array<std::int32_t,5> reflectionBlend{};
};

const EcstasyDrawTransform* EcstasyFrame::CaptureTransform(const float localToWorld[16],
    const CarCinematicScreen& view,const SceneLightContext* lighting)
{
    Require(localToWorld,"Draw transform has no source matrix");
    if(liveTransformBlocks_==0 || liveTransforms_==EcstasyDrawTransformBlock::Capacity) {
        while(liveTransformBlocks_<transformPool_.size() && transformPool_[liveTransformBlocks_].use_count()!=1)
            ++liveTransformBlocks_;
        if(liveTransformBlocks_==transformPool_.size())
            transformPool_.push_back(std::make_shared<EcstasyDrawTransformBlock>());
        capturedTransformBlocks_.push_back(transformPool_[liveTransformBlocks_++]);
        liveTransforms_=0;
    }
    auto* slot=&transformPool_[liveTransformBlocks_-1]->transforms[liveTransforms_++];
    // A pause cache or another retained command can outlive Release().
    // Never overwrite its snapshot, even when the pool slot is reused.
    std::copy_n(localToWorld,16,slot->localToWorld.begin());
    eMulMatrix(slot->localToClip.data(),localToWorld,view.matrices.worldToClip);
    slot->finiteLocalToClip=std::all_of(slot->localToClip.begin(),slot->localToClip.end(),
        [](float value){return std::isfinite(value);});
    std::copy_n(view.matrices.clipToScreen,16,slot->projections[0].begin());
    for(std::size_t kind=1;kind<3;++kind) {
        const auto& source=kind==1?view.matrices.nearProjection:view.matrices.frustumProjection;
        auto& projection=slot->projections[kind];projection.fill(0.0f);
        for(std::size_t axis=0;axis<3;++axis)projection[axis*5]=source.diagonal[axis];
        std::copy_n(source.translation,4,projection.begin()+12);
    }
    if(lighting)slot->lighting=*lighting;else slot->lighting.reset();
    return slot;
}

const std::array<float,16>* EcstasyFrame::CaptureScreenProjection(const CarCinematicScreen& view)
{
    // A view's projection can change between sky/world/UI phases. Deduplicate
    // exact captured values, never retain its mutable matrices by address.
    for(std::size_t index=0;index<liveScreenProjections_;++index)
        if(std::memcmp(screenProjectionPool_[index]->data(),view.matrices.clipToScreen,16*sizeof(float))==0)
            return screenProjectionPool_[index].get();
    if(liveScreenProjections_==screenProjectionPool_.size())
        screenProjectionPool_.push_back(std::make_unique<std::array<float,16>>());
    auto* result=screenProjectionPool_[liveScreenProjections_++].get();
    std::copy_n(view.matrices.clipToScreen,16,result->begin());return result;
}

EcstasyFrame::StripCaptureState EcstasyFrame::CaptureStripState(const float localToWorld[16],
    const CarCinematicScreen& view,const SceneLightContext* lightContext,
    const EcstasyDrawTransform* preparedTransform)
{
    Require(localToWorld,"Solid model has no live transform");
    StripCaptureState state;
    state.phase=phase_;
    state.dashboardProjection=dashboardProjection_;state.inGameMaterials=inGameMaterials_;
    state.environmentUpdated=environmentUpdated_;state.environment=environment_;
    state.frontendEnvironmentTexture=frontendEnvironmentTexture_;
    state.specularFalloffTexture=specularFalloffTexture_;
    state.environmentApplicationState=environmentApplicationState_;
    state.reflectionBlend=nativeRenderPolicy.reflectionBlend;
    auto& base=state.command;
    base.kind=EcstasyDrawKind::SolidStrip;base.zWriteEnabled=zWriteEnabled_;
    base.view=&view;base.target=view.target;base.textureQScale=view.pixelScale;
    base.transform=preparedTransform ? preparedTransform:CaptureTransform(localToWorld,view,lightContext);
    base.projection=&base.transform->projections[dashboardProjection_?2u:0u];
    return state;
}

void EcstasyFrame::RenderStrip(const EditorMarkerModel& model,
    const EditorMarkerSolidGeometry::Strip& strip,const TextureInfo& texture,
    const EditorMarkerLightMaterial* material,const float localToWorld[16],
    const CarCinematicScreen& view,std::int32_t clipClass,std::uint32_t flags,float alphaScale,
    const SceneLightContext* lightContext)
{
    const auto state=CaptureStripState(localToWorld,view,lightContext);
    CaptureStrip(commands_,nextAlphaGroup_,state,model,strip,texture,material,clipClass,flags,alphaScale);
}

void EcstasyFrame::RenderSourceQuad(EditorMarkerSolidGeometry::Strip strip,const TextureInfo& texture,
    const float localToWorld[16],const CarCinematicScreen& view)
{
    Require(strip.pcTrack && strip.pcTrack->technique==1,"Textured source quad lacks its source technique");
    CaptureSourcePacket(std::move(strip),&texture,localToWorld,view);
}
void EcstasyFrame::RenderSourceGouraud(EditorMarkerSolidGeometry::Strip strip,
    const float localToWorld[16],const CarCinematicScreen& view)
{
    Require(strip.pcTrack && strip.pcTrack->technique==5 && !strip.pcTrack->textureEnabled &&
        strip.pcTrack->uvCount==0 && std::all_of(strip.pcTrack->textureKeys.begin(),strip.pcTrack->textureKeys.end(),
            [](auto key){return key==0;}),"Untextured source Gouraud acquired a fabricated TAR");
    CaptureSourcePacket(std::move(strip),nullptr,localToWorld,view);
}
void EcstasyFrame::CaptureSourcePacket(EditorMarkerSolidGeometry::Strip strip,const TextureInfo* texture,
    const float localToWorld[16],const CarCinematicScreen& view)
{
    Require(phase_==Phase::Building && view.target && view.target->enabled && view.matricesCalculated &&
        (!texture || texture->pixels.Data()),"Source quad has no actual frame, matrix or texture owner");
    Require(strip.pcTrack &&
        strip.pcTrack->sourceBlend==5 && (strip.pcTrack->destinationBlend==2 || strip.pcTrack->destinationBlend==6) &&
        strip.positions.size()>=6 && strip.positions.size()<=48 && strip.positions.size()%6==0 &&
        strip.textureCoordinates.size()==strip.positions.size() && strip.sourceColors.size()==strip.positions.size() &&
        strip.colors.size()==strip.positions.size() && strip.pcTrack->extraUv.size()==strip.positions.size() &&
        (!texture || (texture->descriptor && strip.pcTrack->uvCount==1 && strip.pcTrack->textures[0]==texture->descriptor &&
            strip.pcTrack->textureKeys[0]==texture->descriptor->key)),
        "Source quad packet has an invalid explicit source state or texture owner");
    auto packet=std::make_unique<EditorMarkerSolidGeometry::Strip>(std::move(strip));
    EcstasyDrawCommand command;command.kind=EcstasyDrawKind::SolidStrip;command.strip=packet.get();
    command.texture=texture;command.view=&view;command.target=view.target;command.drawFlags=0x4000u;
    command.transform=CaptureTransform(localToWorld,view);command.projection=&command.transform->projections[0];
    command.textureQScale=view.pixelScale;command.zWriteEnabled=false;command.depthSorted=false;
    animatedStrips_.push_back(std::move(packet));commands_.push_back(command);
}

void EcstasyFrame::CaptureStrip(std::vector<EcstasyDrawCommand>& output,
    std::uint64_t& alphaGroups,const StripCaptureState& state,const EditorMarkerModel& model,
    const EditorMarkerSolidGeometry::Strip& strip,const TextureInfo& texture,
    const EditorMarkerLightMaterial* material,std::int32_t clipClass,std::uint32_t flags,float alphaScale)
{
    const auto& view=*state.command.view;
    Require(state.phase==Phase::Building,"Cannot append model geometry to a sealed frame");
    Require(view.target && view.target->enabled && view.matricesCalculated &&
        texture.pixels.Data(),"Solid strip lacks its actual matrix, target or loaded texture");
    Require(strip.positions.size()==strip.textureCoordinates.size() &&
        strip.positions.size()==strip.colors.size(),"Solid strip channels have different extents");
    if (strip.positions.size()<3)return;
    const auto baseIndex=output.size();
    auto& command=output.emplace_back(state.command);
    command.strip=&strip;command.model=&model;
    if(!state.dashboardProjection)command.projection=&command.transform->projections[CaptureMaterialProjectionMode(texture)];
    else Require(texture.descriptor && texture.descriptor->authoredRecord && texture.descriptor->authoredRecordSize>=164,
        "Dashboard material lost its original projection selector");
    if(material && state.inGameMaterials && material->inGameVariant)material=material->inGameVariant.get();
    command.texture=&texture;command.lightMaterial=material;
    command.clipClass=clipClass;command.drawFlags=flags;command.alphaScale=alphaScale;
    command.pcWindowFracture=false;
    if(!strip.sourceColors.empty() && texture.descriptor &&
        (texture.descriptor->key==0x0a155545u || texture.descriptor->key==0x0a155546u ||
         texture.descriptor->key==0x0a155547u) && model.solid && model.solid->geometry &&
        strip.textureIndex>=0 && static_cast<std::size_t>(strip.textureIndex)<model.solid->geometry->textures.size()) {
        // Material resolution can legitimately select the source default
        // bank for this unlit packet. The original pane binding plus the
        // actual replacement fracture image, not that fallback's key,
        // identifies the PC-only tint that must not colour the PS2 cracks.
        constexpr std::uint32_t panes[]{0x7b220ddfu,0x1b0763a0u,0xe7e4ef49u,
            0x4cdebfcau,0x60f8b13cu,0x0ab88f5du};
        const auto original=model.solid->geometry->textures[static_cast<std::size_t>(strip.textureIndex)].key;
        command.pcWindowFracture=std::find(std::begin(panes),std::end(panes),original)!=std::end(panes);
    }
    if(material && material->nativePcPaint) {
        // PC prepare_shader_lighting clamps the surface brightness to .4.
        // Its showroom has no surface sample. Imported courses bind their
        // actual source physical-ground bytes; PAL tracks keep the original
        // native light query, whose alpha is a different authored contract.
        const float surface=state.environmentApplicationState==3 ? 0.0f:
            command.Lighting()?(command.Lighting()->sourceSurfaceBrightness>=0.0f ?
                command.Lighting()->sourceSurfaceBrightness:command.Lighting()->sunlightIntensity):0.0f;
        command.pcSurfaceBrightness=std::max(0.4f,std::clamp(surface,0.0f,1.0f));
        command.pcHotSpecular=state.environmentApplicationState!=3 && surface>0.2f ?
            std::min(1.0f,surface+0.2f):0.0f;
    }
    command.depthSorted=texture.requiresDepthSort;
    if(material && material->nativePcPaint>=3) {
        // Source PC coverage is retained independently of its reflection mask.
        command.depthSorted=true;
        command.rasterState={{material->nativePcPaint==4?0x01000200u:0x01000100u,0,0,0}};
    }
    if (command.depthSorted) {
        // Complete PAL10CBF8 sort-key calculation: centre of the strip bounds,
        // then the supplied model transform, then the actual world-to-view.
        float center[4],world[4],camera[4];
        for (std::size_t axis=0;axis<3;++axis)center[axis]=(strip.minimum[axis]+strip.maximum[axis])*0.5f;
        center[3]=1.0f;eMulVector4(world,command.LocalToWorld().data(),center);
        eMulVector4(camera,view.matrices.worldToView,world);command.sortDepth=camera[2];
    }
    if(flags&0x140u) {
        Require(command.Lighting() && material && strip.normals.size()==strip.positions.size(),
            "Reflected strip lacks its original normal/material/light context");
        command.orderingTexture=&texture;
        const bool pcReflection=material->nativePcPaint && (flags&0x100u);
        if(command.depthSorted || pcReflection)command.alphaGroup=++alphaGroups;
        if(material->nativePcPaint>=3 || pcReflection) {
            // Shipped EASVehicle Paint/Rubber/Glass all mask environment RGB
            // with t0.a (the car atlas), never t1.a (the environment image).
            // Retain that source operand in the destination-alpha lane just
            // before the reflection; this does not change body coverage.
            EcstasyDrawCommand mask=command;mask.pcGlassMask=true;mask.rasterState={{0x00000202u,0,0,0}};
            output.push_back(mask);
        }
        // Source VU0618 updates the base alpha, then0348/0350 submits
        // that base packet. The separate0320 context reuses its ST/RGBA
        // with the real SpecularFalloff texture and destination-alpha ALPHA58.
        if(flags&0x40u) {
            Require(state.specularFalloffTexture && state.specularFalloffTexture->pixels.Data(),
                "Specular material has no authored SpecularFalloff texture");
            EcstasyDrawCommand specular=output[baseIndex];specular.kind=EcstasyDrawKind::SolidSpecularStrip;
            specular.pcWindowFracture=false;
            specular.texture=state.specularFalloffTexture;specular.rasterState={{0x01010200u,64,0,0}};
            output.push_back(specular);
        }
        if(!(flags&0x100u))return;
        if(pcReflection && (flags&0x40u)) {
            // A preceding specular packet writes destination alpha too.
            // Restore this strip's source mask for the environment packet.
            EcstasyDrawCommand mask=output[baseIndex];mask.pcGlassMask=true;mask.rasterState={{0x00000202u,0,0,0}};
            output.push_back(mask);
        }
        EcstasyDrawCommand reflection=output[baseIndex];reflection.kind=EcstasyDrawKind::SolidReflectionStrip;
        reflection.pcWindowFracture=false;
        // PAL10B08C..10B0F8: only the second reflection context outside
        // the frontend uses these five writable ALPHA selectors. Material
        // ALPHA and the first reflection context keep their own source state.
        const auto& blend=state.reflectionBlend;
        const bool overrideReflection=(flags&4u) && state.environmentApplicationState!=3;
        const auto reflectionAlpha=static_cast<std::uint32_t>(blend[0]) |
            (static_cast<std::uint32_t>(blend[1])<<8) |
            (static_cast<std::uint32_t>(blend[2])<<16) |
            (static_cast<std::uint32_t>(blend[3])<<24);
        reflection.rasterState={{material->nativePcPaint ? 0x01010200u:overrideReflection ? reflectionAlpha:0x01000200u,
            static_cast<std::uint32_t>(state.environmentApplicationState==3 ? 64:overrideReflection ? blend[4]:16),0,0}};
        if(state.environmentApplicationState==3) {
            Require(state.frontendEnvironmentTexture && state.frontendEnvironmentTexture->pixels.Data(),
                "Frontend reflected strip has no loaded CarSelectEnvMap texture");
            reflection.texture=state.frontendEnvironmentTexture;
            reflection.showcaseEnvironmentBlend=!material->nativePcPaint;
        } else {
            Require(state.environment,"Reflected strip has no original environment-map owner");
            reflection.texture=nullptr;reflection.sampledTarget=&state.environment->MappedTarget();
            reflection.sampledPreviousFrame=!state.environmentUpdated;
        }
        output.push_back(reflection);
    }
}

// Evaluated directly from authored exponent/amplitude pairs on the PC CPU.
// The per-material table avoids expensive powf calls for every lit vertex.
// The fallback covers programmatically supplied test/editor materials.
static float NativeSpecularResponse(const EditorMarkerLightMaterial& material,
    float base,bool alphaMaterial)
{
    const auto* parameters=material.NativeCoefficients();
    const float exponent=parameters[alphaMaterial ? 12:0];
    const float amplitude=parameters[alphaMaterial ? 13:1];
    base=std::max(base,parameters[2]);
    if(material.nativeSpecularReady && base>=0.1f && base<=1.0f) {
        constexpr float kScale=(EditorMarkerLightMaterial::kNativeResponseSamples-1)/0.9f;
        const float scaled=(base-0.1f)*kScale;
        const auto index=std::min(static_cast<std::size_t>(scaled),
            EditorMarkerLightMaterial::kNativeResponseSamples-2);
        const float fraction=scaled-static_cast<float>(index);
        const auto& values=material.nativeSpecularResponse[alphaMaterial ? 1:0];
        return values[index]+fraction*(values[index+1]-values[index]);
    }
    return amplitude*std::pow(base,exponent);
}

// A material/light pair is immutable while its sealed frame is gathered.
// Prepare these products once for a strip group; the vertex evaluator keeps
// the original diffuse/specular addition and quantization order unchanged.
static std::array<float,4> EvaluateNativeVertexColor(const SceneLightContext& context,
    const EditorMarkerLightMaterial& material,const float position[3],const float normal[3],
    std::uint16_t color,std::uint32_t flags,const NativeVertexLighting& lighting,
    const float* preparedReflection=nullptr)
{
    // Native PC diffuse/specular evaluation. Retain authored lights/material
    // coefficients and the original channel accumulation/blend order.
    const auto* coefficients=material.NativeCoefficients();
    const bool materialAlpha=lighting.materialAlpha;
    const bool litSpecular=lighting.litSpecular;
    const bool alphaSpecular=lighting.alphaSpecular;
    const bool needReflection=lighting.needReflection;
    if(context.sourceTrackCarLighting && material.nativePcPaint && material.nativePcPaint<3 &&
        material.nativeDomain==EditorMarkerLightMaterialDomain::InGame && (flags&0x80u)) {
        // EASVehiclePaint/Rubber source VS: world-normal up*.5+.5,
        // interpolate the two source hemispheres, MIN RGB with one. The
        // directional half-vector is a separate reflection/highlight pass;
        // adding PAL diffuse here would illuminate the PC atlas twice.
        float up=0.0f;for(std::size_t axis=0;axis<3;++axis)up+=normal[axis]*context.sourceAmbientUp[axis];
        const float sky=up*.5f+.5f,ground=1.0f-sky;
        std::array<float,4> output{{0,0,0,1}};
        for(std::size_t axis=0;axis<3;++axis)
            output[axis]=std::min(sky*context.sourceAmbientSky[axis]+ground*context.sourceAmbientGround[axis],1.0f);
        return output;
    }
    float reflection[3]{};
    if(needReflection && preparedReflection)std::copy(preparedReflection,preparedReflection+3,reflection);
    else if(needReflection) {
        float relative[3],twiceDot=0.0f;
        for(std::size_t axis=0;axis<3;++axis) {
            relative[axis]=position[axis]-context.localEye[axis];
            twiceDot+=relative[axis]*normal[axis];twiceDot+=relative[axis]*normal[axis];
        }
        float squared=0.0f;
        for(std::size_t axis=0;axis<3;++axis) {
            reflection[axis]=relative[axis]-normal[axis]*twiceDot;
            squared+=reflection[axis]*reflection[axis];
        }
        const float inverseLength=squared>0.0f ? 1.0f/std::sqrt(squared):0.0f;
        for(auto& axis:reflection)axis*=inverseLength;
    }
    std::array<float,4> output{{static_cast<float>(color&31u)/16.0f,
        static_cast<float>((color>>5)&31u)/16.0f,static_cast<float>((color>>10)&31u)/16.0f,1}};
    // Both released strip dispatchers gate VU1998 on bit0x80 (VU02B8
    // and04E0). Bit0x40 independently requests the alpha-only VU0618
    // pass below. Do not calculate a full three-light color only to replace
    // every channel with the unchanged authored color for that path.
    if(flags&0x80u) {
      std::array<float,3> diffuse{},specular{};
      for(std::size_t light=0;light<3;++light) {
        float normalDot=0.0f;
        for(std::size_t axis=0;axis<3;++axis)
            normalDot+=context.directionMatrix[axis*4+light]*normal[axis];
        diffuse[light]=std::max(normalDot,0.0f);
        if(litSpecular) {
            float reflectionDot=0.0f;
            for(std::size_t axis=0;axis<3;++axis)
                reflectionDot+=context.directionMatrix[axis*4+light]*reflection[axis];
            specular[light]=NativeSpecularResponse(material,reflectionDot,materialAlpha);
        }
      }
      for(std::size_t axis=0;axis<4;++axis) {
        float value=lighting.ambient[axis];
        for(std::size_t light=0;light<3;++light) {
            value+=lighting.diffuse[axis][light]*diffuse[light];
        }
        for(std::size_t light=0;light<3;++light) {
            value+=lighting.specular[axis][light]*specular[light];
        }
        if(axis<3 && !material.nativePcPaint) {
            const float authored=static_cast<float>(((color>>(axis*5))&31u)*8u);
            value*=1.0f+(authored-255.0f)*coefficients[3];
        }
        Require(std::isfinite(value),"Released material lighting produced a non-finite color");
        output[axis]=static_cast<float>(static_cast<std::int32_t>(std::clamp(value,0.0f,255.0f)))/128.0f;
      }
    }
    if(flags&0x40u) {
        // VU0618..09C0 is a subsequent alpha-only write: the RGB from
        // VU1998 (when enabled) or the authored V4_5 stream is unchanged.
        float dot=0;
        if(alphaSpecular)
            for(std::size_t axis=0;axis<3;++axis)dot+=context.directionMatrix[axis*4]*reflection[axis];
        const float specularAlpha=alphaSpecular ? NativeSpecularResponse(material,dot,true):0.0f;
        const float alpha=coefficients[14]+coefficients[15]*specularAlpha;
        Require(std::isfinite(alpha),"Released specular alpha is non-finite");
        output[3]=static_cast<float>(static_cast<std::int32_t>(std::clamp(alpha,0.0f,255.0f)))/128.0f;
    }
    if(material.nativePcPaint && material.nativePcPaint<3)output[3]=1.0f;
    return output;
}

std::array<float,4> EcstasyLitVertexColor(const SceneLightContext& context,
    const EditorMarkerLightMaterial& material,const float position[3],const float normal[3],
    std::uint16_t color,std::uint32_t flags)
{
    const auto lighting=PrepareNativeVertexLighting(context,material,flags);
    return EvaluateNativeVertexColor(context,material,position,normal,color,flags,lighting);
}

static EcstasyReflectionVertex ReflectNativeVertex(const SceneLightContext& context,
    const EditorMarkerLightMaterial& material,const float position[3],const float normal[3],
    std::uint16_t color,std::uint32_t flags,const NativeVertexLighting* lighting,
    bool reuseBaseColor=false)
{
    std::array<float,4> pcHighlight{{0,0,0,1}};
    if(material.nativePcPaint) {
        const auto unit=[](std::array<float,3> v) {float length=0;for(const auto x:v)length+=x*x;
            if(length>0)for(auto& x:v)x/=std::sqrt(length);return v;};
        const auto eye=unit({context.localEye[0]-position[0],context.localEye[1]-position[1],context.localEye[2]-position[2]});
        const auto halfVector=unit({eye[0]+context.directionMatrix[0],eye[1]+context.directionMatrix[4],eye[2]+context.directionMatrix[8]});
        const auto n=unit({normal[0],normal[1],normal[2]});float dot=0;
        for(std::size_t a=0;a<3;++a)dot+=n[a]*halfVector[a];dot=std::max(dot,0.0f);
        const auto* c=material.NativeCoefficients();const float response=std::pow(dot,c[0])+
            (material.nativePcPaint==1 && c[13]!=0?std::pow(dot,c[12]):0.0f);
        for(std::size_t axis=0;axis<3;++axis) {
            const float tint=std::clamp(c[8+axis]+(material.nativePcPaint==1?c[1]*context.colorMatrix[axis]/255.0f:0.0f),0.0f,1.0f);
            pcHighlight[axis]=std::clamp(tint*response,0.0f,1.0f);
        }
    }
    // Native PC sphere-map direction. No console reciprocal-root or VU
    // bit interpretation remains in the vertex hot path.
    const auto inverseLength=[](float squared) {
        return squared>0.0f ? 1.0f/std::sqrt(squared):0.0f;
    };
    float relative[3],reflection[3];float twiceDot=0.0f;
    for(std::size_t axis=0;axis<3;++axis) {
        relative[axis]=position[axis]-context.localEye[axis];
        twiceDot+=relative[axis]*normal[axis];twiceDot+=relative[axis]*normal[axis];
    }
    float squared=0.0f;
    for(std::size_t axis=0;axis<3;++axis) {
        reflection[axis]=relative[axis]-normal[axis]*twiceDot;
        squared+=reflection[axis]*reflection[axis];
    }
    const auto inverse=inverseLength(squared);
    for(auto& axis:reflection)axis*=inverse;
    float mapped[3];
    for(std::size_t axis=0;axis<3;++axis) {
        // The VU negates x,z,w of every matrix column before multiplication.
        const float sign=axis==1 ? 1.0f:-1.0f;
        mapped[axis]=(context.environmentMatrix[axis]*sign)*reflection[0];
        mapped[axis]+=(context.environmentMatrix[4+axis]*sign)*reflection[1];
        mapped[axis]+=(context.environmentMatrix[8+axis]*sign)*reflection[2];
    }
    const float z=mapped[2]+1.0f;
    squared=mapped[0]*mapped[0]+mapped[1]*mapped[1];squared+=z*z;
    const float sphereInverse=inverseLength(squared);
    EcstasyReflectionVertex output;
    output.uv={{0.5f+(mapped[0]*sphereInverse)*0.5f,0.5f+(mapped[1]*sphereInverse)*0.5f}};
    output.color=material.nativePcPaint?pcHighlight:std::array<float,4>{{1,1,1,1}};
    if(!material.nativePcPaint && (flags&4u) && !reuseBaseColor) {
        if(flags&0x80u) {
            Require(lighting!=nullptr,"Reflected vertex lost its prepared material lighting");
            output.color=EvaluateNativeVertexColor(context,material,position,normal,color,flags,*lighting,reflection);
        }
        else output.color={{static_cast<float>(color&31u)/16.0f,
            static_cast<float>((color>>5)&31u)/16.0f,static_cast<float>((color>>10)&31u)/16.0f,1}};
    }
    const auto* coefficients=material.NativeCoefficients();
    const float alpha=coefficients[7]+coefficients[11]*mapped[2];
    Require(std::isfinite(alpha),"Environment material produced non-finite alpha");
    output.color[3]=material.nativePcPaint>=3?1.0f:
        static_cast<float>(static_cast<std::uint32_t>(convertFloatToInt32(alpha))&255u)/128.0f;
    return output;
}

EcstasyReflectionVertex EcstasyReflectVertex(const SceneLightContext& context,
    const EditorMarkerLightMaterial& material,const float position[3],const float normal[3],
    std::uint16_t color,std::uint32_t flags)
{
    if((flags&4u) && (flags&0x80u)) {
        const auto lighting=PrepareNativeVertexLighting(context,material,flags);
        return ReflectNativeVertex(context,material,position,normal,color,flags,&lighting);
    }
    return ReflectNativeVertex(context,material,position,normal,color,flags,nullptr);
}

std::size_t EcstasyFrame::RenderModel(EditorMarkerModel& model,const float localToWorld[16],
    const CarCinematicScreen& view,std::uint32_t flags,float alphaScale,std::int32_t worldFrames,
    const SceneLightContext* lightContext,const std::vector<std::array<float,16>>* boneMatrices,bool emitGeometry,
    const std::vector<EcstasyVisibleStrip>* preparedVisibility,const EcstasyDrawTransform* preparedTransform)
{
    // PAL10DC80 delegates rigid animation before culling and texture-table
    // replacement before strip dispatch. The source's temporary DMA memory
    // is replaced by frame-owned matrix values; all geometry stays borrowed.
    if (!model.solid)return 0;
    Require(localToWorld && model.solid->geometry,"Rendered solid has no decoded geometry owner");
    float animated[16];
    if (!boneMatrices && model.solid->rigidAnimation && model.rigidAnimationStart) {
        const auto time=editorMarkerModelRigidAnimationTime(&model,worldFrames);
        if (time<0)model.rigidAnimationStart=0;
        else {
            float sample[16];
            Require(editorMarkerRigidAnimationMatrixAtTime(model.solid->rigidAnimation,sample,time)!=0,
                "Rigid model animation has no authored frame");
            eMulMatrix(animated,sample,localToWorld);localToWorld=animated;
        }
    }
    editorMarkerModelSetupVertexAnimation(&model,worldFrames);
    if(!emitGeometry && !model.replacement)return 0;
    const auto& visible=preparedVisibility ? *preparedVisibility:visibleScratch_;
    auto& sources=modelStripScratch_;
    auto& chunks=modelCaptureScratch_;
    auto& textures=modelTextureScratch_;
    struct ClearCapture {
        std::vector<EcstasyVisibleStrip>& visible;
        std::vector<ModelStripSource>& sources;
        std::vector<ModelCaptureChunk>& chunks;
        std::vector<const TextureInfo*>& textures;
        std::size_t chunksUsed{};
        ~ClearCapture() {
            visible.clear();sources.clear();textures.clear();
            for(std::size_t index=0;index<chunksUsed;++index) {
                auto& chunk=chunks[index];
                chunk.commands.clear();chunk.animatedStrips.clear();chunk.alphaGroups=0;
            }
        }
    } clear{visibleScratch_,sources,chunks,textures};
    if (!preparedVisibility)
        ecstasyDetermineVisibleStrips(visibleScratch_,model,view,localToWorld,boneMatrices!=nullptr,
            boneMatrices ? 1:((flags&4u) ? 2:1));
    if (visible.empty())return 0;
    // These are the original live model/solid mutations, once and in source
    // order. No worker changes model animation, texture tables or registries.
    if (model.replacement)editorMarkerModelApplyReplacementTextureTable(&model);
    if(!emitGeometry)return 0;
    const auto& geometry=*model.solid->geometry;
    const auto start=commands_.size();
    // The native caller may share a snapshot for static world-space models
    // in this same view/light context. Rigid animation still evaluates first;
    // a changed source matrix gets its own normally captured snapshot.
    const auto* shared=preparedTransform &&
        std::memcmp(preparedTransform->localToWorld.data(),localToWorld,16*sizeof(float))==0 ? preparedTransform:nullptr;
    const auto state=CaptureStripState(localToWorld,view,lightContext,shared);
    const bool environmentEnabled=environmentMappingEnabled!=0;
    std::size_t count=0;
    for(const auto& run:visible)count+=run.count;
    // Task size amortizes queue publication; CPU count is discovered by the
    // shared scheduler and is never restricted to a fixed application cap.
    constexpr std::size_t minimumParallelStrips=512,stripsPerChunk=64;
    const bool parallel=!staticTextureIndex_ && count>=minimumParallelStrips &&
        NativeSceneEffectiveHardwareConcurrency()>1;
    const bool indexedBindings=staticTextureIndex_ && count>=32 && geometry.textures.size()<=count/4;
    if(parallel || indexedBindings) {
        // LookupDescriptor can rebuild a lazy resource index. Resolve every
        // binding on the owner after the original shared-table replacement;
        // workers consume these actual TextureInfo pointers without any
        // registry access, even if optional cache allocation failed.
        textures.reserve(geometry.textures.size());
        for(const auto& binding:geometry.textures) {
            if(indexedBindings) {
                const auto found=staticTextureIndex_->find(binding.texture);
                // An unused binding need not be realized. Preserve the
                // original missing-texture guard at actual strip capture.
                textures.push_back(found==staticTextureIndex_->end()?nullptr:found->second);
            }else textures.push_back(textureInfoForDescriptor(binding.texture));
        }
    }
    const EditorMarkerLightMaterial* fallbackMaterial=nullptr;
    if(model.resources) {
        const auto* root=model.resources->catalogueRoot ? model.resources->catalogueRoot:model.resources;
        fallbackMaterial=root->defaultLightMaterial;
    }
    // Workers borrow the same prepared model transform and light context.
    // The owner keeps these inputs live until the worker join.
    const auto capture=[&](std::size_t index,std::int32_t clipClass,
        std::vector<EcstasyDrawCommand>& output,
        std::vector<std::unique_ptr<EditorMarkerSolidGeometry::Strip>>& posedStrips,
        std::uint64_t& alphaGroups) {
        Require(index<geometry.strips.size(),"Visible strip run leaves its actual model");
        const auto& strip=geometry.strips[index];
        if (strip.flags&0x400u)return;
        if(untexturedPcGouraud(strip)) {
            // NamedGouraud's source shader consumes authored RGBA, never a TAR.
            // Capture a real textureless command; Vulkan's unused descriptor
            // bindings are owned by the backend, not a fabricated game image.
            Require(!boneMatrices && !state.dashboardProjection,"Unsupported animated source NamedGouraud owner");
            Require(state.phase==Phase::Building && view.target && view.target->enabled && view.matricesCalculated,
                "Source NamedGouraud lacks its actual frame/target/matrix owner");
            Require(strip.positions.size()==strip.textureCoordinates.size() && strip.positions.size()==strip.colors.size() &&
                strip.sourceColors.size()==strip.positions.size(),"Source NamedGouraud channels have different extents");
            if((flags&8u) || strip.positions.size()<3)return;
            auto& command=output.emplace_back(state.command);command.strip=&strip;command.model=&model;
            command.texture=nullptr;command.lightMaterial=nullptr;command.depthSorted=false;
            command.clipClass=clipClass;command.drawFlags=strip.flags&~0x1c0u;
            if(clipClass==1)command.drawFlags|=0x200u;
            command.alphaScale=alphaScale;return;
        }
        const auto& descriptor=stripTexture(geometry,strip);
        const TextureInfo* texture=nullptr;
        if(indexedBindings)texture=textures[static_cast<std::size_t>(strip.textureIndex)];
        else if(staticTextureIndex_) {
            const auto found=staticTextureIndex_->find(&descriptor);
            if(found!=staticTextureIndex_->end())texture=found->second;
        } else texture=parallel ? textures[static_cast<std::size_t>(strip.textureIndex)]:
            textureInfoForDescriptor(&descriptor);
        Require(texture,"Model texture is absent from the canonical TexturePack");
        // Final RenderStrips10DF1C..10DF50: target's alpha-only/opaque-only
        // passes are encoded by caller flags8/16; no second strip list.
        if ((flags&8u) && !texture->requiresDepthSort)return;
        if (((flags&16u) || view.target->opaqueOnly) && texture->requiresDepthSort)return;
        const EditorMarkerLightMaterial* material=nullptr;
        if (strip.lightMaterialIndex>=0 &&
            static_cast<std::size_t>(strip.lightMaterialIndex)<geometry.lightMaterials.size())
            material=geometry.lightMaterials[static_cast<std::size_t>(strip.lightMaterialIndex)];
        if (!material)material=fallbackMaterial;
        // Preserve the source strip flags and its texture4F/final74 predicate.
        auto draw=static_cast<std::uint32_t>(strip.flags)|(texture->drawFlag4Enabled ? 4u:0u);
        if (clipClass==1)draw|=0x200u;
        if ((flags&1u) || !environmentEnabled)draw&=~0x100u;
        if (flags&2u)draw&=~0x80u;
        if (!lightContext)draw&=~0x1c0u; // released10DDE0 null-context mask
        const auto* submitted=&strip;
        if(boneMatrices) {
            // PAL10D778 DoBlendingOnStrip copies the actual strip packet and
            // changes XYZ only. Its three embedded low bytes are two bone
            // indices and an unscaled8-bit blend value, not extra channels.
            auto animatedStrip=std::make_unique<EditorMarkerSolidGeometry::Strip>(strip);
            animatedStrip->nativeVertexRevision=0;
            for(auto& position:animatedStrip->positions) {
                std::array<std::uint32_t,3> encoded{};
                std::memcpy(encoded.data(),position.data(),sizeof(encoded));
                const auto first=encoded[0]&255u,second=encoded[1]&255u,weight=encoded[2]&255u;
                const auto transformVertex=[&](std::uint32_t bone,float outputVertex[4]) {
                    Require(bone<boneMatrices->size(),"Animated vertex bone exceeds its retained skeleton");
                    eMulVector3(outputVertex,(*boneMatrices)[bone].data(),position.data());
                };
                float posed[4];
                if(weight==0)transformVertex(first,posed);
                else if(weight==1)transformVertex(second,posed);
                else {
                    float other[4];transformVertex(first,posed);transformVertex(second,other);
                    const float blend=static_cast<float>(weight)*(1.0f/256.0f);
                    for(std::size_t axis=0;axis<3;++axis)
                        posed[axis]=posed[axis]*(1.0f-blend)+other[axis]*blend;
                }
                std::copy(posed,posed+3,position.begin());
            }
            submitted=animatedStrip.get();posedStrips.push_back(std::move(animatedStrip));
        }
        CaptureStrip(output,alphaGroups,state,model,*submitted,*texture,material,clipClass,draw,alphaScale);
    };
    if(!parallel) {
        for(const auto& run:visible)for(std::size_t index=run.first;index<run.first+run.count;++index)
            capture(index,run.clipClass,commands_,animatedStrips_,nextAlphaGroup_);
        return commands_.size()-start;
    }
    sources.reserve(count);
    for(const auto& run:visible)for(std::size_t index=run.first;index<run.first+run.count;++index)
        sources.push_back({index,run.clipClass});
    const auto chunkCount=count/stripsPerChunk+(count%stripsPerChunk!=0);
    if(chunks.size()<chunkCount)chunks.resize(chunkCount);
    clear.chunksUsed=chunkCount;
    RunNativeSceneJobs(chunkCount,[&](std::size_t chunkIndex) {
        auto& chunk=chunks[chunkIndex];
        const auto first=chunkIndex*stripsPerChunk;
        const auto last=first+std::min(stripsPerChunk,count-first);
        chunk.commands.reserve((last-first)*3);
        for(auto index=first;index<last;++index)
            capture(sources[index].index,sources[index].clipClass,
                chunk.commands,chunk.animatedStrips,chunk.alphaGroups);
    },2);
    std::size_t commandCount=0,posedCount=0;
    for(std::size_t index=0;index<chunkCount;++index) {
        commandCount+=chunks[index].commands.size();posedCount+=chunks[index].animatedStrips.size();
    }
    commands_.reserve(commands_.size()+commandCount);
    animatedStrips_.reserve(animatedStrips_.size()+posedCount);
    // Restore source strip order, then each strip's base/specular/reflection
    // order. Alpha IDs are assigned by that same ordered commit; scheduling
    // cannot alter transparent groups or any later stable alpha/texture sort.
    for(std::size_t index=0;index<chunkCount;++index) {
        auto& chunk=chunks[index];
        for(auto& strip:chunk.animatedStrips)animatedStrips_.push_back(std::move(strip));
        for(auto& command:chunk.commands)if(command.alphaGroup)command.alphaGroup+=nextAlphaGroup_;
        commands_.insert(commands_.end(),chunk.commands.begin(),chunk.commands.end());
        nextAlphaGroup_+=chunk.alphaGroups;
    }
    return commands_.size()-start;
}

void EcstasyDisplayFrameRate(frontend::FlailerResources& resources,
    frontend::FlailerRenderManager& render,const CarCinematicScreen& view,EcstasyFrame& frame)
{
    // Independent PC overlays use the actual global font. The FPS toggle
    // never gates DEBUG, and DEBUG never supplies the displayed frame rate.
    const auto* debugCaption=applicationDebugToolsEnabled?joystickNativeDebugCaption():nullptr;
    if(!applicationShowFrameRate && !debugCaption)return;
    constexpr std::uint32_t fontKey=0x5C10A676u;
    const auto* font=resources.FindFont(fontKey);
    if(!font || !font->GetTextureInfo(resources))return;
    const auto drawCaption=[&](const char* caption,float y) {
        frontend::FlailerTextChunk text;
        text.kind=1;text.visible=1;text.fontKey=fontKey;text.formatOptions=2;
        text.topLeftX=8.0f;text.topLeftY=y;text.scaleX=text.scaleY=0.75f;
        const auto length=std::strlen(caption);
        Require(length<std::numeric_limits<std::uint32_t>::max(),"Native overlay text exceeds its owned capacity");
        text.color=0xffffffffu;text.textCapacity=static_cast<std::uint32_t>(length+1);
        text.ownedText.resize(text.textCapacity+1,0);text.text=text.ownedText.data();text.SetString(caption);
        try {
            render.RenderFlailerText(resources,text,nullptr,nullptr,nullptr,1.0f);
            render.RenderLayer(0,view,frame);
        } catch(...) {text.DeleteFlailerStrip();throw;}
        // The captured frame retains the actual strip until retirement.
        text.DeleteFlailerStrip();
    };
    if(applicationShowFrameRate) {
        const auto caption=hp2::nativeFrameRateCaption();
        drawCaption(caption.data(),8.0f);
    }
    if(debugCaption)drawCaption(debugCaption,applicationShowFrameRate?24.0f:8.0f);
}

void EcstasyDisplayFrame(const EcstasySceneBindings& scene,EcstasyFrame& frame)
{
    // PAL112858: retain original environment/world/car/filter/HUD phases.
    // Native packets capture the state that the console consumed immediately;
    // the GPU endpoint owns only images, dependencies and completion fences.
    Require(frame.State()==EcstasyFrame::Phase::Building && scene.clock &&
        scene.ui.resources && scene.ui.render,"eDisplayFrame lacks its live frame/UI owners");
    frame.SetPresentationAdvance(scene.advancePresentation);
    frame.CaptureDisplayOffsets(*scene.clock); // original ePutDisplayEnvironment reads both source offsets
    auto& views=scene.views;auto& render=*scene.ui.render;
    // PAL11293C..1129C8 writes the physical screen Z format before
    // UpdateGifTags105BC8..105C5C propagates it to logical targets0..5.
    // The rear target7 owns a separate PSMZ16S buffer (SetScreenBuffers
    //106B0C..106B78); environment targets8..14 keep their own PSMZ16.
    const auto screenDepthFormat=scene.flow && scene.flow->inGameFlag ? 0x31:0x3a;
    for(std::size_t index=0;index<3;++index) {
        auto& view=views.screens[index];
        if(view.target)view.target->format=screenDepthFormat;
        if(view.auxiliaryTarget)view.auxiliaryTarget->format=screenDepthFormat;
    }
    if(views.screens[3].target)views.screens[3].target->format=0x3a;
    auto* resources=scene.ui.resources->Models().resourceRegistry;
    Require(resources,"Display frame has no canonical resource owner");
    auto* simulation=scene.track ? scene.track->Simulation():nullptr;
    const auto applicationState=scene.applicationState ? *scene.applicationState:0;
    if(scene.advancePresentation && scene.environmentMap && scene.environmentMap->enabled)
        UpdateEnvironmentMapCameras(*scene.environmentMap,views,simulation ? simulation->world:nullptr,
            scene.track ? scene.track->Players():nullptr,applicationState,scene.clock->realTimeElapsed);
    frame.CaptureEnvironment(scene.environmentMap,*resources,applicationState,views.renderFrameCounter,
        scene.flow && scene.flow->inGameFlag!=0);
    ecstasyViewsUpdateMode(&views);
    ecstasyViewsApplyMode(&views);
    if(applicationState==3 && views.screens[0].target) {
        // The car previews share the same centered design area as their menu.
        const auto& display=*views.screens[0].target;
        const auto fit=hp2::nativeFitAspect({display.width,display.height},{4,3});
        for(std::size_t i=1;i<3;++i) {
            auto& view=views.screens[i];
            for(auto* target:{view.target,view.auxiliaryTarget}) {
                if(!target || !target->enabled)continue;
                target->left=(display.width-fit.first)/2;target->top=(display.height-fit.second)/2;
                target->width=fit.first;target->height=fit.second;
            }
        }
    }
    const auto active=[](const CarCinematicScreen& view) {
        return view.enabled && view.view && view.target && view.target->enabled;
    };
    for(auto& view:views.screens)if(active(view))
        Require(ecstasyViewCalculateMatrices(&views,&view,0,0,0)==CAR_CINEMATIC_OK,
            "Original view projection could not be calculated");
    if(scene.screens) {
        Require(scene.frontendFrame,"Screen model callbacks have no actual frontend frame owner");
        // Clear the previous frame before BeginFrame enqueues current UI.
        // CompleteSubmissions must not erase newly generated clipped text.
        scene.frontendFrame->Clear();
    }
    render.BeginFrame(*scene.ui.resources,scene.ui.language,
        static_cast<float>(scene.clock->realTimer)*0.0002500000118743628f);
    if(scene.screens)scene.screens->RenderModels(scene.advancePresentation);
    // PAL112C1C: opaque frontend cars precede the sky/background. Their
    // owner targets player view1/2; view0 remains the Flailer camera.
    if(scene.applicationState && *scene.applicationState==3)
        for(std::size_t i=1;i<3;++i)if(active(views.screens[i])) {
            ecstasyViewSetCurrent(&views,&views.screens[i]);
            RenderFrontEndCars(views.screens[i],frame,scene.clock->worldTimeFrames,
                views.presentationLayout,true,false,true,false);
        }
    frame.AttachAlphaPolys();
    auto& frontend=views.screens[0];
    const auto renderFlailerLayer=[&](std::int32_t layer) {
        // PAL112F78/113B58/113B98/113BE0: each nonempty UI layer
        // immediately flushes both source lists before the next layer.
        // Texture priorities apply within that boundary. Deferring all UI
        // until one final flush moves the priority7 preview fade after the
        // nearer logo/help/thumbnail layers and makes the whole shop blink.
        if(render.RenderLayer(layer,frontend,frame)) {
            frame.AttachSolidPolys();frame.AttachAlphaPolys();
        }
    };
    const auto* sky=scene.track ? scene.track->Sky():nullptr;
    // Source-PC gameplay draws compartments, then sky and persistent models
    // in one main viewport. This is a per-frame binding to the live course,
    // not a PC-car flag or a setting retained after returning to frontend.
    const auto* sourceTrack=scene.flow && scene.flow->inGameFlag && applicationState!=3 &&
        scene.track && scene.track->trackFile && scene.track->trackFile->Loaded() ?
        scene.track->trackFile->Resources().track:nullptr;
    const bool sourceViewport=sourceTrack && sourceTrack->CurrentInfo() &&
        sourceTrack->CurrentInfo()->nativeAddonFlags && scene.track->trackFile->Resources().terrain &&
        scene.track->trackFile->Resources().terrain->Topology().importedGroundCount>0;
    // PAL112E38 disables Z writes for the sky packet group; PAL112F24
    // restores them after its flush. Depth testing remains enabled, so
    // opaque frontend cars already submitted can still occlude the sky.
    frame.SetZWriteState(0);
    if(sky)for(std::size_t i=1;i<10;++i) {
        auto& view=views.screens[i];if(!active(view))continue;
        if(sourceViewport && i<4)continue;
        Require(ecstasyViewCalculateMatrices(&views,&view,100.0f,50000.0f,0)==CAR_CINEMATIC_OK,
            "Original sky projection could not be calculated");
        ecstasyViewSetCurrent(&views,&view);sky->StuffSky(view,frame,scene.clock->worldTimeFrames);
    }
    frame.AttachAlphaPolys();
    frame.SetZWriteState(1);
    if(active(frontend))for(std::int32_t layer=24;layer>=20;--layer)
        renderFlailerLayer(layer);
    frame.AttachAlphaPolys();
    // PAL1130F0 reads the actual InGameFlag330540 before adding any
    // scenery views. A decoded track file alone does not enable drawing:
    // textures/fixups and enabled sound owners are still loading then.
    // EndGameFlowLoadingTrackSpecific owns publication of this same flag.
    Require(!scene.track || scene.flow,"Track drawing has no original GameFlow owner");
    auto* scenery=scene.flow && scene.flow->inGameFlag && scene.track &&
        scene.track->trackFile && scene.track->trackFile->Loaded() ?
        scene.track->trackFile->Resources().scenery:nullptr;
    for(std::size_t i=1;i<10;++i) {
        auto& view=views.screens[i];if(!active(view))continue;
        // PAL113030..11304C supplies32 only to the cubemap culling far
        // override. Raster/depth projection retains the actual camera range.
        const float clipFar=view.id>=4 && view.id<10 ? 32.0f:0.0f;
        // Original PC environment_view initializes controller+60 to15000.
        // Adapt only the imported main render frustum; preserve Camera state,
        // near/FOV and the existing user distance expansion. Auxiliary PAL
        // environment targets retain their separately authored projection.
        const bool sourceView=sourceViewport && i<4;
        const float sourceFar=sourceView ? 15000.0f*nativeViewDistanceScale(view.id):0.0f;
        Require(ecstasyViewCalculateMatrices(&views,&view,0,sourceFar,clipFar)==CAR_CINEMATIC_OK,
            "Original world projection could not be calculated");
        ecstasyViewSetCurrent(&views,&view);
        if(sourceView)frame.AppendSourceViewportClear(view);
        const auto sourceFirst=frame.Commands().size();
        // PAL10F928 reads TheRaceParameters+0C (the retained reverse owner).
        // Its0/1 gates are independent of the auxiliary-view bits.
        std::uint32_t mask=(views.presentationLayout==3 || views.presentationLayout==4) ? 0x10u:0x11u;
        if(view.id>=4 && view.id<10)mask|=0x102u;
        if(scenery) {
            Require(scene.parameters,"Scenery source filter has no live RaceParameters");
            if(scene.parameters->reverse==0)mask|=8u;
            if(scene.parameters->reverse==1)mask|=4u;
            scenery->Render(view,frame,mask,scene.clock->worldTimeFrames,
                scene.retainPausedScenery,scene.emitSceneryGeometry);
            if(sourceView && sky && scene.emitSceneryGeometry) {
                const auto skyFirst=frame.Commands().size();
                sky->StuffSky(view,frame,scene.clock->worldTimeFrames);
                frame.PlaceSourceSkyBeforeDirectory(sourceFirst,skyFirst,view);
            }
            if(i<4 && scene.emitSceneryGeometry && scenery->SourceStartLineCount())
                (void)scenery->RenderSourceStartLines(view,frame);
        }
        // PAL113250 follows StuffScenery11321C and precedes the sun and
        // active camera mover. NIS actors retain their actual replay poses.
        if(i<4 && scene.track && scene.track->NisManagers())
            (void)DrawNisObjects(*scene.track->NisManagers(),view,frame);
        // PAL113284 follows NIS and precedes RenderClans. Only the source
        // transfer operation is gated by InGameFlag; glare owns its timer.
        if(i<4 && !resources->Sun().HasSourceGlows())resources->Sun().StuffSun(view,frame,*scene.clock,
            scene.flow && scene.flow->inGameFlag!=0);
        // PAL1132C4 -> RenderClans1AB810 consumes the original world's
        // live SkidSets on primary views1..3. The source1AACC0 polygons
        // already contain world positions and the authored material texture.
        if(i<4 && simulation && simulation->world) {
            std::vector<SkidRenderQuad> skidQuads;
            WorldClans(*simulation->world).PrepareRender(view.matrices.worldToClip,view,skidQuads,scene.advancePresentation);
            for(const auto& quad:skidQuads) {
                frontend::FlailerPoly polygon;polygon.rasterState=quad.rasterState;
                for(std::size_t vertex=0;vertex<quad.vertices.size();++vertex) {
                    polygon.vertices[vertex].position=quad.vertices[vertex].position;
                    polygon.vertices[vertex].textureCoordinate=quad.vertices[vertex].textureCoordinate;
                    polygon.vertices[vertex].color=quad.vertices[vertex].color;
                }
                frame.RenderPolygon3D(polygon,textureInfoForDescriptor(quad.texture),eMathIdentityMatrix,view);
            }
        }
        // PAL11333C consumes the active (native last) mover virtual Render.
        // ZonePreview emits into FrameEffects; ordinary camera Render is empty.
        if(i<4)Require(carCinematicRenderMovers(&view,&frame)==CAR_CINEMATIC_OK,
            "Camera mover rendering lost its canonical active owner");
        if(i<4 && scene.track && scene.track->Players())
            Require(carFramePlayerRenderPlayers(scene.track->Players(),&view,&frame)!=0,
                "Player visible driving line lost its original owner");
        // PAL11334C: the original WorldObject list follows scenery on the
        // primary views1..3 and precedes RenderFlailerModels. Fern shakers
        // hide their authored static placement while this very model lives.
        if(i<4 && simulation && simulation->world)
            (void)RenderWorldObjects(WorldObjects(*simulation->world),view,frame,
                scene.clock->worldTimeFrames);
        // PAL11335C follows world objects with the authored light-flare pack.
        if(i<4 && scene.track && scene.flow)
            (void)RenderWorldLightFlares(scene.track->files.Registry().Lights(),
                scene.track->files.Registry(),view,frame,scene.flow->inGameFlag!=0);
    }
    // The source RenderFlailerModels stage follows background/scenery and
    // precedes RenderCars. Each queued model retains its actual view; the
    // view0 Flailer projection must not replace the track/car preview camera.
    if(scene.frontendFrame && !scene.frontendFrame->models.empty()) {
        for(const auto& request:scene.frontendFrame->models) {
            Require(request.model && request.viewNumber>=0 && request.viewNumber<10,
                "Frontend model request lost its actual resource or view owner");
            auto& modelView=views.screens[request.viewNumber];
            Require(active(modelView),"Frontend model request targets a disabled original view");
            ecstasyViewSetCurrent(&views,&modelView);
            frame.RenderModel(*const_cast<EditorMarkerModel*>(request.model),request.transform.data(),
                modelView,0,1.0f,scene.clock->worldTimeFrames);
        }
        scene.frontendFrame->modelDrawCpuClosureRequired=false;
    }
    // PAL113378/113388: separate FrameEffects and WorldEffects lists share
    // allocation pools, not live particles. Both borrow the retained catalogue.
    if(scene.effects) {
        auto& catalogue=resources->Effects();
        for(std::size_t i=1;i<4;++i)if(active(views.screens[i])) {
            ecstasyViewSetCurrent(&views,&views.screens[i]);
            (void)RenderWorldParticles(scene.effects->FrameParticles(),catalogue,views.screens[i],frame);
            (void)RenderWorldParticles(scene.effects->Particles(),catalogue,views.screens[i],frame);
        }
    }
    // PAL1134A4 calls AttachSolidPolys10BB20, not AttachAlphaPolys10B838.
    // Keep the particles/scenery alpha list pending until after car solids.
    // The scenery reflected strips read the previous mapped image; later
    // cars read the current update. Capture that version in each packet.
    frame.AttachSolidPolys();
    if(scene.environmentMap && scene.environmentMap->enabled && scene.flow && scene.flow->inGameFlag &&
        active(frontend))scene.environmentMap->CreatePrimitives(frame);
    frame.AttachSolidPolys(); // PAL1135B8: remap solid chain only.
    if(simulation && simulation->world && std::any_of(views.screens+1,views.screens+4,active)) {
        Require(scene.parameters && scene.applicationState && scene.track->Players(),
            "RenderCars damage pass lacks the original race/player owners");
        Require(scene.track->Session(),"Car damage display has no canonical RaceCoordinator");
        const CarDamageDisplayBindings display{scene.track->files.Registry(),*scene.parameters,
            scene.track->Session()->state,*scene.track->Players(),simulation->pursuit,frontend,frame};
        RenderCarsForViews(*simulation->world,views,frame,*scene.clock,display,scene.track->ViewMovers());
    }
    // PAL1136BC/1136D4: reflected frontend cars, then the transparent
    // normal pass, after the ordinary race-car pass on views1..3.
    for(std::size_t i=1;i<4;++i)if(active(views.screens[i])) {
        ecstasyViewSetCurrent(&views,&views.screens[i]);
        RenderFrontEndCars(views.screens[i],frame,scene.clock->worldTimeFrames,
            views.presentationLayout,false,true,true,true);
        RenderFrontEndCars(views.screens[i],frame,scene.clock->worldTimeFrames,
            views.presentationLayout,true,false,false,true);
    }
    frame.AttachSolidPolys(); // PAL113714 completes the car solid chains.
    // PAL1137CC flushes the shared world alpha list after particles AND cars.
    // OverlayRVMImages1137F4 has its own following solid/alpha flush, before
    // DisplayRVMs later samples the completed offscreen image.
    frame.AttachAlphaPolys();
    // SOURCE_PC_EFFECTS_AFTER_CARS: source PC immediate effects follow its
    // vehicle preparation/draws. Imported additive packets must not enter
    // the earlier PAL particle stage and be overwritten by later car paint.
    // Ordinary PAL sunlight/particles retain their existing owners/order.
    // TrackB decoding publishes the source descriptors before asynchronous
    // textures and ActivateTrack's image borrows are ready. Use the same
    // GameFlow publication as scenery, including loading and teardown frames.
    if(scene.flow && scene.flow->inGameFlag && resources->Sun().HasSourceGlows()) {
        for(std::size_t i=1;i<4;++i)if(active(views.screens[i])) {
            ecstasyViewSetCurrent(&views,&views.screens[i]);
            resources->Sun().StuffSun(views.screens[i],frame,*scene.clock,
                scene.flow && scene.flow->inGameFlag!=0);
        }
        frame.AttachSolidPolys();frame.AttachAlphaPolys();
    }
    if(scene.flow && scene.flow->inGameFlag && scene.effects) {
        for(std::size_t i=1;i<4;++i)if(active(views.screens[i])) {
            ecstasyViewSetCurrent(&views,&views.screens[i]);
            (void)RenderSourceWorldParticles(scene.effects->Particles(),resources->Effects(),views.screens[i],frame);
        }
    }
    if(scene.track)frame.OverlayRVMImages(views,scene.track->files.Registry());
    frame.AttachAlphaPolys();
    // PAL113818..113880: cockpit models use the third captured projection,
    // then complete their own solid/alpha stage before the depth effects.
    for(std::size_t i=1;i<4;++i)if(active(views.screens[i])) {
        ecstasyViewSetCurrent(&views,&views.screens[i]);
        RenderDashboards(views.screens[i],frame,scene.clock->worldTimeFrames);
    }
    frame.AttachSolidPolys();frame.AttachAlphaPolys();
    if(scene.flow && scene.flow->inGameFlag) {
        frame.AttachFog(views);
        frame.AttachDepthOfField(views);
    }
    frame.AttachBlackAndWhite(views); // PAL113900, before DisplayFilter113A44.
    // PAL1139F0..113A8C: mask alpha precedes destination-alpha history blend.
    frame.SetZWriteState(0);
    if(resources)frame.DisplayFilter(views,*resources);
    frame.DisplayRadialBlur(views);
    frame.DisplayBlendPrevious(views);
    frame.SetZWriteState(1);
    // Source113A90..113D80: effect-free HUD packets, followed by resumption
    // of the selected mode. Each packet captures its issuing render policy;
    // later Gather cannot leak the resumed scene state into these HUD draws.
    SuspendRenderEggs();
    try {
        if(active(frontend)) {
            ecstasyViewSetCurrent(&views,&frontend);
            // PAL113AEC..113B48 disables Z writes around DisplayRVMs, flushes
            // that target-texture polygon, then restores writes before the HUD.
            frame.SetZWriteState(0);frame.DisplayRVMs(views,frontend);frame.AttachAlphaPolys();frame.SetZWriteState(1);
            for(std::int32_t layer=15;layer>=0;--layer)renderFlailerLayer(layer);
            for(std::int32_t layer=19;layer>=16;--layer)renderFlailerLayer(layer);
            for(std::int32_t layer=28;layer>=25;--layer)renderFlailerLayer(layer);
            // Final113C1C..113C50 visits pPlayersByIndex after the HUD layers
            // and calls Player::RenderTrackMap181C08 for every live Player.
            // TrackMap's native immediate polygons use the same layer transport;
            // flush those newly submitted polygons before retiring this frame.
            if(auto* players=scene.track ? scene.track->Players():nullptr) {
                Require(players->count>=0 && players->count<=2,"TrackMap player count is outside the original table");
                for(std::int32_t index=0;index<players->count;++index) {
                    Require(players->players[index],"TrackMap player table has no live owner");
                    carFramePlayerRenderTrackMap(players->players[index]);
                }
                for(std::int32_t layer=15;layer>=0;--layer)renderFlailerLayer(layer);
            }
        }
        if(active(frontend)) {
            EcstasyDisplayFrameRate(*scene.ui.resources,render,frontend,frame);
            frame.AttachAlphaPolys();
        }
        render.EndFrame();
    } catch(...) {
        // Native allocation/resource errors must not leave Stomper suspended
        // after an aborted UI frame. Normal resource ownership remains live.
        ResumeRenderEggs();
        throw;
    }
    ResumeRenderEggs();
    frame.AttachAlphaPolys();
    // PAL113FD8 is after every current-frame texture context. Native Gather
    // reads borrowed pixels later, so the equivalent update follows CPU capture.
    if(scene.advancePresentation && !scene.deferPresentationUpdates) {
        if(scene.effects)Require(worldParticlesAdvance(&scene.effects->FrameParticles(),scene.clock->realTimeElapsed)==WORLD_SERVICES_OK,
            "FrameEffects lost its original real-time update owner");
        frame.AdvanceTextureAnimationsAfterCompletion(*resources,*scene.clock);
    }
    ++views.renderFrameCounter; // PAL11405C/114064/114090 eFrameCounter, not VBlank/GameTime.
}

void EcstasyFrame::RetireStripAfterCompletion(frontend::FlailerStrip& strip)
{
    Require(phase_==Phase::Building && strip.pool && strip.retentionCount,
        "Graphics frame requires the actual retained Flailer strip");
    retainedStrips_.push_back(&strip);
}

void EcstasyFrame::Seal()
{
    Require(phase_==Phase::Building,"Graphics frame was already sealed");
    AttachAlphaPolys();phase_=Phase::Ready;
}
void EcstasyFrame::MarkSubmitted()
{
    Require(phase_==Phase::Ready,"Graphics frame is not ready for submission");phase_=Phase::Submitted;
}
void EcstasyFrame::Complete()
{
    Require(phase_==Phase::Submitted,"CPU capture completion has no submitted frame");
    auto* textures=textureAnimationResources_;
    const auto worldFrames=textureAnimationWorldFrames_,realFrames=textureAnimationRealFrames_;
    if(environment_)environment_->CompleteCameraCapture(environmentCameraFaces_);
    Release();phase_=Phase::Complete;
    if(textures)texturePackRegistry.UpdateAnimations(textures->Models(),worldFrames,realFrames);
}
void EcstasyFrame::CancelBeforeSubmit()
{
    Require(phase_==Phase::Building || phase_==Phase::Ready,"Submitted graphics frame cannot be cancelled");
    Release();phase_=Phase::Complete;
}
void EcstasyFrame::BeginNextFrame()
{
    Require(phase_==Phase::Complete,"Only a completed graphics frame can be reused");
    Require(commands_.empty() && pendingAlphaCommands_.empty() && orderingScratch_.empty() &&
        capturedTransformBlocks_.empty() && liveTransformBlocks_==0 && liveTransforms_==0 && liveScreenProjections_==0 &&
        visibleScratch_.empty() && modelStripScratch_.empty() && modelTextureScratch_.empty() && depthTransfers_.empty() &&
        retainedStrips_.empty() && worldPolygons_.empty() && liveWorldStrips_==0 &&
        animatedStrips_.empty() && liveParticleGroups_==0 && !textureAnimationResources_,
        "Completed graphics frame still owns a submitted borrower");
    zWriteEnabled_=true;dashboardProjection_=false;inGameMaterials_=false;sourceDepthDirect_=false;sourceTrackFog_={};sourceTrackSkyFog_={};pendingAlphaBegin_=0;nextAlphaGroup_=0;nextFeedbackGroup_=0;
    displayTranslation_={};sourceDisplayExtent_={};textureTime_=0;
    environment_=nullptr;frontendEnvironmentTexture_=nullptr;specularFalloffTexture_=nullptr;
    environmentApplicationState_=0;renderFrameCounter_=0;environmentUpdated_=false;advancesPresentation_=true;
    textureAnimationWorldFrames_=0;textureAnimationRealFrames_=0;
    phase_=Phase::Building;
}
void EcstasyFrame::Release() noexcept
{
    textureAnimationResources_=nullptr;environmentCameraFaces_=0;
    commands_.clear();pendingAlphaCommands_.clear();orderingScratch_.clear();visibleScratch_.clear();depthTransfers_.clear();
    modelStripScratch_.clear();modelTextureScratch_.clear();
    for(auto& chunk:modelCaptureScratch_) {
        chunk.commands.clear();chunk.animatedStrips.clear();chunk.alphaGroups=0;
    }
    worldPolygons_.clear();
    for(std::size_t index=0;index<liveParticleGroups_;++index)particleGroups_[index]->clear();
    liveParticleGroups_=0;
    for(std::size_t index=0;index<liveWorldStrips_;++index)worldStrips_[index]->clear();
    liveWorldStrips_=0;
    animatedStrips_.clear();
    for (auto* strip:retainedStrips_)strip->pool->Complete(*strip);
    retainedStrips_.clear();
    capturedTransformBlocks_.clear();
    liveTransformBlocks_=0;liveTransforms_=0;liveScreenProjections_=0;
}
} // namespace hp2
void graphicsNotifyPresentationComplete() noexcept {
    graphicsVideoBlankCounter.fetch_add(1,std::memory_order_release);
}

#ifdef HP2_ENABLE_VULKAN
#include "inc/EcstasyDataE.hpp"

namespace hp2 {
namespace {
std::uint32_t vulkanInstanceVersion(bool generatedCommands=false)
{
    std::uint32_t loaderVersion=VK_API_VERSION_1_0;
    const auto instanceVersion=reinterpret_cast<PFN_vkEnumerateInstanceVersion>(
        vkGetInstanceProcAddr(VK_NULL_HANDLE,"vkEnumerateInstanceVersion"));
    if(instanceVersion)vkRequired(instanceVersion(&loaderVersion),"vkEnumerateInstanceVersion");
    Require(loaderVersion>=VK_API_VERSION_1_1,"The native renderer requires Vulkan 1.1 or newer");
    return std::min(loaderVersion,generatedCommands ? VK_API_VERSION_1_3:VK_API_VERSION_1_2);
}

VkInstance createVulkanInstance(std::uint32_t apiVersion,const std::vector<const char*>& extensions)
{
    VkApplicationInfo application{};application.sType=VK_STRUCTURE_TYPE_APPLICATION_INFO;
    application.pApplicationName="NFSHP2 native PAL port";application.pEngineName="Ecstasy";
    application.apiVersion=apiVersion;
    VkInstanceCreateInfo create{};create.sType=VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO;
    create.pApplicationInfo=&application;create.enabledExtensionCount=static_cast<std::uint32_t>(extensions.size());
    create.ppEnabledExtensionNames=extensions.data();
    VkInstance instance{};
    vkRequired(vkCreateInstance(&create,nullptr,&instance),"vkCreateInstance");
    return instance;
}

std::vector<VkPhysicalDevice> vulkanPhysicalDevices(VkInstance instance)
{
    for(;;) {
        std::uint32_t count{};
        vkRequired(vkEnumeratePhysicalDevices(instance,&count,nullptr),"vkEnumeratePhysicalDevices");
        if(!count)return {};
        std::vector<VkPhysicalDevice> devices(count);
        const auto result=vkEnumeratePhysicalDevices(instance,&count,devices.data());
        if(result==VK_INCOMPLETE)continue;
        vkRequired(result,"vkEnumeratePhysicalDevices");
        devices.resize(count);
        return devices;
    }
}

std::vector<VkQueueFamilyProperties> vulkanQueueFamilies(VkPhysicalDevice device)
{
    std::uint32_t count{};
    vkGetPhysicalDeviceQueueFamilyProperties(device,&count,nullptr);
    std::vector<VkQueueFamilyProperties> properties(count);
    vkGetPhysicalDeviceQueueFamilyProperties(device,&count,properties.data());
    properties.resize(count);
    return properties;
}

std::string vulkanAdapterId(VkPhysicalDevice device)
{
    VkPhysicalDeviceIDProperties id{};id.sType=VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_ID_PROPERTIES;
    VkPhysicalDeviceProperties2 query{};query.sType=VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PROPERTIES_2;
    query.pNext=&id;vkGetPhysicalDeviceProperties2(device,&query);
    if(std::all_of(std::begin(id.deviceUUID),std::end(id.deviceUUID),[](auto byte){return byte==0;}))return {};
    constexpr char hex[]="0123456789abcdef";
    std::string key;key.reserve(2*VK_UUID_SIZE);
    for(const auto byte:id.deviceUUID) {
        key.push_back(hex[byte>>4]);
        key.push_back(hex[byte&15]);
    }
    return key;
}

NativePcieLink vulkanPcieLink(VkPhysicalDevice device,std::uint32_t vendor) noexcept
{
    NativePcieLink result;
#ifdef _WIN32
    // Optional read-only driver query. No NVML import/deployment requirement;
    // absent APIs, Wine and unsupported adapters retain the ordinary path.
    if(vendor!=0x10de)return result;
    try {
        std::uint32_t count{};
        if(vkEnumerateDeviceExtensionProperties(device,nullptr,&count,nullptr)!=VK_SUCCESS)return result;
        std::vector<VkExtensionProperties> extensions(count);
        if(vkEnumerateDeviceExtensionProperties(device,nullptr,&count,extensions.data())!=VK_SUCCESS)return result;
        if(std::none_of(extensions.begin(),extensions.end(),[](const auto& extension) {
            return std::strcmp(extension.extensionName,VK_EXT_PCI_BUS_INFO_EXTENSION_NAME)==0;
        }))return result;
        VkPhysicalDevicePCIBusInfoPropertiesEXT pci{};pci.sType=VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PCI_BUS_INFO_PROPERTIES_EXT;
        VkPhysicalDeviceProperties2 properties{};properties.sType=VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PROPERTIES_2;
        properties.pNext=&pci;vkGetPhysicalDeviceProperties2(device,&properties);
        char bus[32]{};std::snprintf(bus,sizeof(bus),"%08x:%02x:%02x.%x",pci.pciDomain,pci.pciBus,pci.pciDevice,pci.pciFunction);
        static std::mutex mutex;
        static std::map<std::string,NativePcieLink> cache;
        const std::lock_guard<std::mutex> lock(mutex);
        if(const auto found=cache.find(bus);found!=cache.end())return found->second;
        struct DriverLibrary {
            HMODULE module=LoadLibraryExW(L"nvml.dll",nullptr,LOAD_LIBRARY_SEARCH_SYSTEM32);
            using Status=int(__cdecl*)();
            Status shutdown{};bool initialized{};
            ~DriverLibrary(){if(initialized)shutdown();if(module)FreeLibrary(module);}
        } library;
        if(library.module) {
            using Device=void*;
            using Find=int(__cdecl*)(const char*,Device*);
            using Query=int(__cdecl*)(Device,unsigned*);
            const auto init=reinterpret_cast<DriverLibrary::Status>(GetProcAddress(library.module,"nvmlInit_v2"));
            library.shutdown=reinterpret_cast<DriverLibrary::Status>(GetProcAddress(library.module,"nvmlShutdown"));
            const auto find=reinterpret_cast<Find>(GetProcAddress(library.module,"nvmlDeviceGetHandleByPciBusId_v2"));
            const auto generation=reinterpret_cast<Query>(GetProcAddress(library.module,"nvmlDeviceGetCurrPcieLinkGeneration"));
            const auto width=reinterpret_cast<Query>(GetProcAddress(library.module,"nvmlDeviceGetCurrPcieLinkWidth"));
            const auto maximumGeneration=reinterpret_cast<Query>(GetProcAddress(library.module,"nvmlDeviceGetMaxPcieLinkGeneration"));
            const auto maximumWidth=reinterpret_cast<Query>(GetProcAddress(library.module,"nvmlDeviceGetMaxPcieLinkWidth"));
            if(init && library.shutdown && find && generation && width && maximumGeneration && maximumWidth && init()==0) {
                library.initialized=true;Device target{};
                result.known=find(bus,&target)==0 && generation(target,&result.generation)==0 &&
                    width(target,&result.width)==0 && maximumGeneration(target,&result.maximumGeneration)==0 &&
                    maximumWidth(target,&result.maximumWidth)==0;
            }
        }
        cache.emplace(bus,result);
    }catch(...) {return {};}
#else
    (void)device;(void)vendor;
#endif
    return result;
}
}

std::vector<EcstasyVulkanAdapter> ecstasyVulkanAdapters()
{
#ifdef _WIN32
    const std::vector<const char*> extensions{VK_KHR_SURFACE_EXTENSION_NAME,VK_KHR_WIN32_SURFACE_EXTENSION_NAME};
#else
    const std::vector<const char*> extensions;
#endif
    struct TemporaryInstance {
        VkInstance value;
        ~TemporaryInstance(){vkDestroyInstance(value,nullptr);}
    } instance{createVulkanInstance(vulkanInstanceVersion(),extensions)};
#ifdef _WIN32
    const auto supportsPresentation=reinterpret_cast<PFN_vkGetPhysicalDeviceWin32PresentationSupportKHR>(
        vkGetInstanceProcAddr(instance.value,"vkGetPhysicalDeviceWin32PresentationSupportKHR"));
    Require(supportsPresentation,"Vulkan cannot query Win32 presentation support");
#endif
    std::vector<EcstasyVulkanAdapter> adapters;
    for(const auto device:vulkanPhysicalDevices(instance.value)) {
        VkPhysicalDeviceProperties properties{};vkGetPhysicalDeviceProperties(device,&properties);
        if(properties.apiVersion<VK_API_VERSION_1_1 || properties.deviceType==VK_PHYSICAL_DEVICE_TYPE_CPU)continue;
        const auto families=vulkanQueueFamilies(device);
        bool supported=false;
        for(std::uint32_t index=0;index<families.size();++index) {
            const auto& family=families[index];
            if(!family.queueCount || !(family.queueFlags&VK_QUEUE_GRAPHICS_BIT))continue;
#ifdef _WIN32
            if(!supportsPresentation(device,index))continue;
#endif
            supported=true;
            break;
        }
        if(!supported)continue;
        auto id=vulkanAdapterId(device);
        if(id.empty() || std::any_of(adapters.begin(),adapters.end(),[&](const auto& adapter){return adapter.id==id;}))continue;
        adapters.push_back({std::move(id),properties.deviceName});
    }
    return adapters;
}

static std::filesystem::path PipelineCachePath(const VkPhysicalDeviceProperties& properties)
{
#ifdef _WIN32
    wchar_t directory[32768];const auto count=GetEnvironmentVariableW(L"LOCALAPPDATA",directory,32768);
    if(!count || count>=32768)return {};
    char name[160]{};const auto prefix=std::snprintf(name,sizeof(name),"%08x-%08x-%08x-",
        properties.vendorID,properties.deviceID,properties.driverVersion);
    for(unsigned i=0;i<VK_UUID_SIZE;++i)std::snprintf(name+prefix+i*2,3,"%02x",properties.pipelineCacheUUID[i]);
    return std::filesystem::path(directory)/L"NFSHP2"/L"Cache"/L"Vulkan"/(std::string(name)+".bin");
#else
    return {};
#endif
}

static std::vector<std::uint8_t> ReadPipelineCache(const VkPhysicalDeviceProperties& properties)
{
    try {
        const auto path=PipelineCachePath(properties);if(path.empty())return {};
        std::ifstream file(path,std::ios::binary|std::ios::ate);if(!file)return {};
        const auto size=file.tellg();if(size<32 || size>64*1024*1024)return {};
        std::vector<std::uint8_t> bytes(static_cast<std::size_t>(size));file.seekg(0);
        if(!file.read(reinterpret_cast<char*>(bytes.data()),size))return {};
        if(ReadU32(bytes.data())<32 || ReadU32(bytes.data())>bytes.size() ||
            ReadU32(bytes.data()+4)!=VK_PIPELINE_CACHE_HEADER_VERSION_ONE ||
            ReadU32(bytes.data()+8)!=properties.vendorID || ReadU32(bytes.data()+12)!=properties.deviceID ||
            std::memcmp(bytes.data()+16,properties.pipelineCacheUUID,VK_UUID_SIZE)!=0)return {};
        platform::RecordSessionEvent("renderer.pipeline_cache","Loaded validated driver cache");
        return bytes;
    } catch(...) {return {};}
}

void EcstasyVulkanDevice::Storage::SavePipelineCache() noexcept
{
    // Save after queue/compiler retirement, never perform filesystem IO in
    // the frame path. A missing/read-only cache cannot prevent the game exit.
    try {
        if(!pipelineCache || pipelines.empty())return;
        const auto path=PipelineCachePath(properties);if(path.empty())return;
        std::size_t size{};if(vkGetPipelineCacheData(device,pipelineCache,&size,nullptr)!=VK_SUCCESS ||
            size<32 || size>64*1024*1024)return;
        std::vector<std::uint8_t> bytes(size);
        if(vkGetPipelineCacheData(device,pipelineCache,&size,bytes.data())!=VK_SUCCESS)return;
        std::filesystem::create_directories(path.parent_path());
#ifdef _WIN32
        const auto temporary=std::filesystem::path(path.wstring()+L"."+std::to_wstring(GetCurrentProcessId())+L".tmp");
        {std::ofstream out(temporary,std::ios::binary|std::ios::trunc);
            if(!out.write(reinterpret_cast<const char*>(bytes.data()),size))return;
            out.close();if(!out)return;}
        if(!MoveFileExW(temporary.c_str(),path.c_str(),MOVEFILE_REPLACE_EXISTING|MOVEFILE_WRITE_THROUGH)) {
            std::error_code error;std::filesystem::remove(temporary,error);
        }
#endif
    } catch(...) {}
}

void EcstasyVulkanDevice::Storage::Initialize()
{
    Require(options.width && options.height && options.logicalWidth && options.logicalHeight,"Vulkan target dimensions must be positive");
    Require(options.anisotropy==2 || options.anisotropy==4 || options.anisotropy==8 || options.anisotropy==16,
        "Native anisotropy must be 2, 4, 8 or 16");
    switch(options.antialiasing) {
    case EcstasyAntialiasing::Off:case EcstasyAntialiasing::Fxaa:
    case EcstasyAntialiasing::SmaaHigh:case EcstasyAntialiasing::SmaaUltra:break;
    case EcstasyAntialiasing::Msaa2:samples=VK_SAMPLE_COUNT_2_BIT;break;
    case EcstasyAntialiasing::Msaa4:samples=VK_SAMPLE_COUNT_4_BIT;break;
    case EcstasyAntialiasing::Msaa8:samples=VK_SAMPLE_COUNT_8_BIT;break;
    default:throw std::runtime_error("Unknown native antialiasing mode");
    }
    const auto apiVersion=vulkanInstanceVersion(options.deviceGeneratedCommands);
    std::vector<const char*> extensions;
    bool surfaceMaintenance=false;
    if (options.nativeWindow) {
#ifdef _WIN32
        Require(options.nativeInstance,"A Win32 Vulkan surface requires its real HINSTANCE");
        extensions={VK_KHR_SURFACE_EXTENSION_NAME,VK_KHR_WIN32_SURFACE_EXTENSION_NAME};
        if(options.presentationFenceSync) {
            std::uint32_t count{};
            vkRequired(vkEnumerateInstanceExtensionProperties(nullptr,&count,nullptr),"vkEnumerateInstanceExtensionProperties");
            std::vector<VkExtensionProperties> available(count);
            vkRequired(vkEnumerateInstanceExtensionProperties(nullptr,&count,available.data()),"vkEnumerateInstanceExtensionProperties");
            const auto has=[&](const char* name) {return std::any_of(available.begin(),available.end(),
                [&](const auto& value){return std::strcmp(value.extensionName,name)==0;});};
            surfaceMaintenance=has(VK_EXT_SURFACE_MAINTENANCE_1_EXTENSION_NAME) && has(VK_KHR_GET_SURFACE_CAPABILITIES_2_EXTENSION_NAME);
            if(surfaceMaintenance) {
                extensions.push_back(VK_KHR_GET_SURFACE_CAPABILITIES_2_EXTENSION_NAME);
                extensions.push_back(VK_EXT_SURFACE_MAINTENANCE_1_EXTENSION_NAME);
            }
        }
#else
        throw std::runtime_error("This Vulkan build has no native window surface for this platform");
#endif
    }
    surfaceModeCapabilities=surfaceMaintenance;
    instance=createVulkanInstance(apiVersion,extensions);
#ifdef _WIN32
    if(options.nativeWindow) {
        VkWin32SurfaceCreateInfoKHR createSurface{};createSurface.sType=VK_STRUCTURE_TYPE_WIN32_SURFACE_CREATE_INFO_KHR;
        createSurface.hinstance=static_cast<HINSTANCE>(options.nativeInstance);
        createSurface.hwnd=static_cast<HWND>(options.nativeWindow);
        vkRequired(vkCreateWin32SurfaceKHR(instance,&createSurface,nullptr,&surface),"vkCreateWin32SurfaceKHR");
    }
#endif
    const auto devices=vulkanPhysicalDevices(instance);
    Require(!devices.empty(),"No Vulkan physical device is available");
    int selectedScore=-1;
    for (auto candidate:devices) {
        VkPhysicalDeviceProperties candidateProperties{};vkGetPhysicalDeviceProperties(candidate,&candidateProperties);
        if(candidateProperties.apiVersion<VK_API_VERSION_1_1 ||
            (candidateProperties.deviceType==VK_PHYSICAL_DEVICE_TYPE_CPU && !options.allowSoftwareDevice))continue;
        if(!options.adapterId.empty() && vulkanAdapterId(candidate)!=options.adapterId)continue;
        const auto familyProperties=vulkanQueueFamilies(candidate);
        for (std::uint32_t family=0;family<familyProperties.size();++family) {
            if(!familyProperties[family].queueCount || !(familyProperties[family].queueFlags&VK_QUEUE_GRAPHICS_BIT))continue;
            if (surface) {
                VkBool32 supported{};vkRequired(vkGetPhysicalDeviceSurfaceSupportKHR(candidate,family,surface,&supported),"vkGetPhysicalDeviceSurfaceSupportKHR");
                if (!supported)continue;
            }
            const int score=candidateProperties.deviceType==VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU ? 3 :
                candidateProperties.deviceType==VK_PHYSICAL_DEVICE_TYPE_INTEGRATED_GPU ? 2 : 1;
            if(score>selectedScore) {physical=candidate;queueFamily=family;properties=candidateProperties;
                timestampValidBits=familyProperties[family].timestampValidBits;selectedScore=score;}
            break;
        }
    }
    Require(physical!=VK_NULL_HANDLE,options.adapterId.empty() ? (options.allowSoftwareDevice ?
        "No Vulkan graphics queue supports the actual window surface":
        "No hardware Vulkan graphics device supports the requested surface; CPU software devices are disabled"):
        "The selected Vulkan adapter is unavailable or cannot present on this monitor. Choose another adapter or Automatic in the launcher");
    vkGetPhysicalDeviceMemoryProperties(physical,&memoryProperties);
    VkDeviceSize geometryHeap=0;
    for(std::uint32_t heap=0;heap<memoryProperties.memoryHeapCount;++heap)
        if(memoryProperties.memoryHeaps[heap].flags&VK_MEMORY_HEAP_DEVICE_LOCAL_BIT)
            geometryHeap=std::max(geometryHeap,memoryProperties.memoryHeaps[heap].size);
    auto geometryBudget=std::min<VkDeviceSize>(64u*1024u*1024u,geometryHeap/64u);
    if(options.residentGeometryByteLimit)geometryBudget=std::min<VkDeviceSize>(geometryBudget,options.residentGeometryByteLimit);
    residentGeometry.Configure(static_cast<std::size_t>(geometryBudget/VkResidentGeometryCache::SlotBytes));
    // Keep single-strip ranges alongside their resident geometry slots.
    // The merged ranges use the remainder of the same index memory budget.
    const auto indexBudget=static_cast<std::uint32_t>((geometryBudget/4)/sizeof(std::uint32_t));
    Require(residentGeometry.FixedIndexCount()<=indexBudget,"Resident strip index slots exceed their budget");
    residentIndexCache.Configure(indexBudget-residentGeometry.FixedIndexCount());
    // On UMA (or coherent device-local BAR memory), the GPU may read the
    // mapped vertex/index buffers directly. A discrete GPU with separate
    // host and local heaps instead receives a single GPU-side transfer per
    // frame, rather than fetching every indexed vertex over host memory.
    // No source vertex, index, draw order, shader or attachment is changed.
    const VkMemoryPropertyFlags coherentLocal=VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT|
        VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT|VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;
    for(std::uint32_t index=0;index<memoryProperties.memoryTypeCount;++index)
        if((memoryProperties.memoryTypes[index].propertyFlags&coherentLocal)==coherentLocal)
            geometryMemory=GeometryMemory::LocalCoherent;
    if(geometryMemory==GeometryMemory::HostCoherent &&
        properties.deviceType==VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU)
        geometryMemory=GeometryMemory::StagedDeviceLocal;
    pcieLink=vulkanPcieLink(physical,properties.vendorID);
    const bool transferUploads=options.transferUploadReference || pcieLink.Narrow();
    if(transferUploads && properties.deviceType==VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU)
        geometryMemory=GeometryMemory::StagedDeviceLocal;
    // Shader transforms/materials and MDI commands are read repeatedly by
    // the GPU. HOST_VISIBLE alone selected system RAM on discrete adapters,
    // even when resident vertices themselves were already device-local.
    // Stream these compact tables once, then read them entirely in VRAM.
    const bool referenceHost=options.drawDataMemory==EcstasyDrawDataMemory::HostReference;
    const bool referenceStaging=options.drawDataMemory==EcstasyDrawDataMemory::StagedReference;
    Require(referenceHost || referenceStaging || options.drawDataMemory==EcstasyDrawDataMemory::Automatic,
        "Unknown native draw-data memory policy");
    stagedDrawData=referenceStaging || (!referenceHost && geometryMemory==GeometryMemory::StagedDeviceLocal);
    deltaDrawUploads=transferUploads && stagedDrawData;
    drawDataMemoryFlags=stagedDrawData?VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT:
        (!referenceHost && geometryMemory==GeometryMemory::LocalCoherent)?coherentLocal:
        VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT|VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;
    char adapterDetails[384]{};
    const auto* memoryMode=geometryMemory==GeometryMemory::LocalCoherent ? "local-coherent":
        geometryMemory==GeometryMemory::StagedDeviceLocal ? "staged-device-local":"host-coherent";
    const auto adapterId=vulkanAdapterId(physical);
    std::snprintf(adapterDetails,sizeof(adapterDetails),
        "adapter=%s vendor=%04x device=%04x api=%u.%u.%u geometry=%s uuid=%s selection=%s",
        properties.deviceName,properties.vendorID,properties.deviceID,VK_VERSION_MAJOR(properties.apiVersion),
        VK_VERSION_MINOR(properties.apiVersion),VK_VERSION_PATCH(properties.apiVersion),memoryMode,adapterId.c_str(),
        options.adapterId.empty() ? "automatic":"explicit");
    platform::RecordSessionEvent("renderer.adapter",adapterDetails);
    char linkDetail[224]{};
    std::snprintf(linkDetail,sizeof(linkDetail),"known=%u generation=%u lanes=%u maximum_generation=%u maximum_lanes=%u transfer_uploads=%u delta_tables=%u",
        pcieLink.known?1u:0u,pcieLink.generation,pcieLink.width,pcieLink.maximumGeneration,pcieLink.maximumWidth,
        transferUploads?1u:0u,deltaDrawUploads?1u:0u);
    platform::RecordSessionEvent("renderer.pcie",linkDetail);
    // A sample count must work for both physical attachment formats, not
    // merely appear in the device's general color-limit mask.
    const auto imageProperties=reinterpret_cast<PFN_vkGetPhysicalDeviceImageFormatProperties>(
        vkGetInstanceProcAddr(instance,"vkGetPhysicalDeviceImageFormatProperties"));
    Require(imageProperties,"Vulkan image-format capability query is unavailable");
    VkImageFormatProperties colorProperties{},depthProperties{};
    vkRequired(imageProperties(physical,VK_FORMAT_R8G8B8A8_UNORM,VK_IMAGE_TYPE_2D,VK_IMAGE_TILING_OPTIMAL,
        VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT,0,&colorProperties),"vkGetPhysicalDeviceImageFormatProperties(color)");
    VkImageFormatProperties sampledColorProperties{};
    vkRequired(imageProperties(physical,VK_FORMAT_R8G8B8A8_UNORM,VK_IMAGE_TYPE_2D,VK_IMAGE_TILING_OPTIMAL,
        VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT|VK_IMAGE_USAGE_TRANSFER_SRC_BIT|VK_IMAGE_USAGE_SAMPLED_BIT,
        0,&sampledColorProperties),"vkGetPhysicalDeviceImageFormatProperties(sampled resolved color)");
    Require((sampledColorProperties.sampleCounts&VK_SAMPLE_COUNT_1_BIT)!=0,
        "Selected GPU cannot sample its resolved scene color image");
    vkRequired(imageProperties(physical,VK_FORMAT_D32_SFLOAT,VK_IMAGE_TYPE_2D,VK_IMAGE_TILING_OPTIMAL,
        VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT,0,&depthProperties),"vkGetPhysicalDeviceImageFormatProperties(depth)");
    VkImageFormatProperties sampledDepthProperties{};
    vkRequired(imageProperties(physical,VK_FORMAT_D32_SFLOAT,VK_IMAGE_TYPE_2D,VK_IMAGE_TILING_OPTIMAL,
        VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT|VK_IMAGE_USAGE_TRANSFER_SRC_BIT|VK_IMAGE_USAGE_SAMPLED_BIT,
        0,&sampledDepthProperties),"vkGetPhysicalDeviceImageFormatProperties(sampled resolved depth)");
    Require((sampledDepthProperties.sampleCounts&VK_SAMPLE_COUNT_1_BIT)!=0,
        "Selected GPU cannot sample its resolved D32 depth image");
    const auto supportedSampleCounts=properties.limits.framebufferColorSampleCounts&
        properties.limits.framebufferDepthSampleCounts&colorProperties.sampleCounts&depthProperties.sampleCounts;
    Require((supportedSampleCounts&samples)!=0,
        "Selected GPU does not support the requested MSAA sample count for both color and depth; choose a lower MSAA mode");
    const bool coreDepthResolve=std::min(apiVersion,properties.apiVersion)>=VK_API_VERSION_1_2;
    std::vector<const char*> deviceExtensions;
    if(surface)deviceExtensions.push_back(VK_KHR_SWAPCHAIN_EXTENSION_NAME);
    if(samples!=VK_SAMPLE_COUNT_1_BIT) {
        if(!coreDepthResolve) {
            const auto enumerate=reinterpret_cast<PFN_vkEnumerateDeviceExtensionProperties>(
                vkGetInstanceProcAddr(instance,"vkEnumerateDeviceExtensionProperties"));
            Require(enumerate,"Vulkan device-extension query is unavailable");
            std::uint32_t extensionCount{};
            vkRequired(enumerate(physical,nullptr,&extensionCount,nullptr),"vkEnumerateDeviceExtensionProperties");
            std::vector<VkExtensionProperties> available(extensionCount);
            vkRequired(enumerate(physical,nullptr,&extensionCount,available.data()),"vkEnumerateDeviceExtensionProperties");
            for(const auto* extension:{VK_KHR_CREATE_RENDERPASS_2_EXTENSION_NAME,VK_KHR_DEPTH_STENCIL_RESOLVE_EXTENSION_NAME}) {
                Require(std::any_of(available.begin(),available.end(),[&](const VkExtensionProperties& value) {
                    return std::strcmp(value.extensionName,extension)==0;}),
                    "Selected GPU cannot resolve multisample scene depth; MSAA requires Vulkan 1.2 or the depth-stencil-resolve extensions");
                deviceExtensions.push_back(extension);
            }
        }
        VkPhysicalDeviceDepthStencilResolveProperties resolveProperties{};
        resolveProperties.sType=VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_DEPTH_STENCIL_RESOLVE_PROPERTIES;
        VkPhysicalDeviceProperties2 allProperties{};allProperties.sType=VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PROPERTIES_2;
        allProperties.pNext=&resolveProperties;
        const auto getProperties=reinterpret_cast<PFN_vkGetPhysicalDeviceProperties2>(
            vkGetInstanceProcAddr(instance,"vkGetPhysicalDeviceProperties2"));
        Require(getProperties,"Vulkan depth-resolve capability query is unavailable");
        getProperties(physical,&allProperties);
        Require((resolveProperties.supportedDepthResolveModes&VK_RESOLVE_MODE_SAMPLE_ZERO_BIT)!=0,
            "Selected GPU does not provide the required sample-zero depth resolve");
    }
    const float priority=1.0f;VkDeviceQueueCreateInfo queueCreate{};queueCreate.sType=VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO;
    queueCreate.queueFamilyIndex=queueFamily;queueCreate.queueCount=1;queueCreate.pQueuePriorities=&priority;
    VkDeviceCreateInfo deviceCreate{};deviceCreate.sType=VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO;
    deviceCreate.queueCreateInfoCount=1;deviceCreate.pQueueCreateInfos=&queueCreate;
    VkPhysicalDeviceFeatures supported{},enabled{};vkGetPhysicalDeviceFeatures(physical,&supported);
    if(options.textureFilter==EcstasyTextureFilter::Anisotropic && supported.samplerAnisotropy) {
        enabled.samplerAnisotropy=VK_TRUE;
        actualAnisotropy=std::min(static_cast<float>(options.anisotropy),properties.limits.maxSamplerAnisotropy);
    }
    nativeMultiDraw=options.streamTransformBatching && supported.multiDrawIndirect &&
        supported.drawIndirectFirstInstance && properties.limits.maxDrawIndirectCount>1;
    if(nativeMultiDraw) {
        enabled.multiDrawIndirect=VK_TRUE;enabled.drawIndirectFirstInstance=VK_TRUE;
    }
    VkPhysicalDeviceDescriptorIndexingFeatures textureFeatures{};
    textureFeatures.sType=VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_DESCRIPTOR_INDEXING_FEATURES;
    if(nativeMultiDraw && coreDepthResolve) {
        VkPhysicalDeviceFeatures2 features{};
        features.sType=VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2;features.pNext=&textureFeatures;
        const auto query=reinterpret_cast<PFN_vkGetPhysicalDeviceFeatures2>(
            vkGetInstanceProcAddr(instance,"vkGetPhysicalDeviceFeatures2"));
        if(query)query(physical,&features);
        if(textureFeatures.runtimeDescriptorArray && textureFeatures.descriptorBindingPartiallyBound &&
            textureFeatures.shaderSampledImageArrayNonUniformIndexing) {
            const auto& limits=properties.limits;
            // Reserve the three ordinary image bindings and the frame SSBO.
            // Each material uses the same three samplers as its direct draw.
            const auto slots=std::min({limits.maxPerStageDescriptorSamplers,limits.maxPerStageDescriptorSampledImages,
                limits.maxDescriptorSetSamplers,limits.maxDescriptorSetSampledImages,limits.maxPerStageResources-1u,771u});
            if(slots>=27u) {
                batchTextureCapacity=(slots-3u)/3u;
                textureFeatures={};
                textureFeatures.sType=VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_DESCRIPTOR_INDEXING_FEATURES;
                textureFeatures.runtimeDescriptorArray=VK_TRUE;
                textureFeatures.descriptorBindingPartiallyBound=VK_TRUE;
                textureFeatures.shaderSampledImageArrayNonUniformIndexing=VK_TRUE;
                deviceCreate.pNext=&textureFeatures;
            }
        }
    }
    VkPhysicalDeviceSwapchainMaintenance1FeaturesEXT presentFeatures{};
    presentFeatures.sType=VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_SWAPCHAIN_MAINTENANCE_1_FEATURES_EXT;
    if(surfaceMaintenance) {
        std::uint32_t count{};
        vkRequired(vkEnumerateDeviceExtensionProperties(physical,nullptr,&count,nullptr),"vkEnumerateDeviceExtensionProperties(present)");
        std::vector<VkExtensionProperties> available(count);
        vkRequired(vkEnumerateDeviceExtensionProperties(physical,nullptr,&count,available.data()),"vkEnumerateDeviceExtensionProperties(present)");
        if(std::any_of(available.begin(),available.end(),[](const auto& value) {
            return std::strcmp(value.extensionName,VK_EXT_SWAPCHAIN_MAINTENANCE_1_EXTENSION_NAME)==0;})) {
            VkPhysicalDeviceFeatures2 features{};features.sType=VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2;
            features.pNext=&presentFeatures;vkGetPhysicalDeviceFeatures2(physical,&features);
            if(presentFeatures.swapchainMaintenance1) {
                deviceExtensions.push_back(VK_EXT_SWAPCHAIN_MAINTENANCE_1_EXTENSION_NAME);
                presentFeatures.pNext=const_cast<void*>(deviceCreate.pNext);deviceCreate.pNext=&presentFeatures;
                presentFenceSync=true;
            }
        }
    }
    const auto* originalFeatureChain=deviceCreate.pNext;
    VkPhysicalDeviceDeviceGeneratedCommandsFeaturesEXT generatedFeatures{};
    generatedFeatures.sType=VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_DEVICE_GENERATED_COMMANDS_FEATURES_EXT;
    VkPhysicalDeviceBufferDeviceAddressFeatures addressFeatures{};
    addressFeatures.sType=VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_BUFFER_DEVICE_ADDRESS_FEATURES;
    VkPhysicalDeviceMaintenance5FeaturesKHR maintenanceFeatures{};
    maintenanceFeatures.sType=VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_MAINTENANCE_5_FEATURES_KHR;
    if(options.deviceGeneratedCommands && nativeMultiDraw && batchTextureCapacity>=64 &&
        std::min(apiVersion,properties.apiVersion)>=VK_API_VERSION_1_3) {
        std::uint32_t count{};
        vkRequired(vkEnumerateDeviceExtensionProperties(physical,nullptr,&count,nullptr),"vkEnumerateDeviceExtensionProperties(generated)");
        std::vector<VkExtensionProperties> available(count);
        vkRequired(vkEnumerateDeviceExtensionProperties(physical,nullptr,&count,available.data()),"vkEnumerateDeviceExtensionProperties(generated)");
        const auto has=[&](const char* name) {return std::any_of(available.begin(),available.end(),
            [&](const auto& value){return std::strcmp(value.extensionName,name)==0;});};
        if(has(VK_EXT_DEVICE_GENERATED_COMMANDS_EXTENSION_NAME) && has(VK_KHR_MAINTENANCE_5_EXTENSION_NAME)) {
            generatedFeatures.pNext=&addressFeatures;addressFeatures.pNext=&maintenanceFeatures;
            VkPhysicalDeviceFeatures2 features{};features.sType=VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2;
            features.pNext=&generatedFeatures;vkGetPhysicalDeviceFeatures2(physical,&features);
            generatedProperties.sType=VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_DEVICE_GENERATED_COMMANDS_PROPERTIES_EXT;
            VkPhysicalDeviceProperties2 all{};all.sType=VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PROPERTIES_2;
            all.pNext=&generatedProperties;vkGetPhysicalDeviceProperties2(physical,&all);
            constexpr auto stages=VK_SHADER_STAGE_VERTEX_BIT|VK_SHADER_STAGE_FRAGMENT_BIT;
            nativeGeneratedCommands=generatedFeatures.deviceGeneratedCommands && addressFeatures.bufferDeviceAddress &&
                maintenanceFeatures.maintenance5 && generatedProperties.deviceGeneratedCommandsMultiDrawIndirectCount &&
                (generatedProperties.supportedIndirectCommandsShaderStagesPipelineBinding&stages)==stages &&
                generatedProperties.maxIndirectPipelineCount>=32 && generatedProperties.maxIndirectCommandsTokenCount>=3 &&
                generatedProperties.maxIndirectCommandsTokenOffset>=8 &&
                generatedProperties.maxIndirectCommandsIndirectStride>=sizeof(GeneratedSequence);
            if(nativeGeneratedCommands) {
                generatedFeatures.dynamicGeneratedPipelineLayout=VK_FALSE;
                addressFeatures.bufferDeviceAddressCaptureReplay=addressFeatures.bufferDeviceAddressMultiDevice=VK_FALSE;
                maintenanceFeatures.pNext=const_cast<void*>(deviceCreate.pNext);deviceCreate.pNext=&generatedFeatures;
                deviceExtensions.push_back(VK_EXT_DEVICE_GENERATED_COMMANDS_EXTENSION_NAME);
                deviceExtensions.push_back(VK_KHR_MAINTENANCE_5_EXTENSION_NAME);
            }
        }
    }
    deviceCreate.pEnabledFeatures=&enabled;
    deviceCreate.enabledExtensionCount=static_cast<std::uint32_t>(deviceExtensions.size());
    deviceCreate.ppEnabledExtensionNames=deviceExtensions.data();
    auto createResult=vkCreateDevice(physical,&deviceCreate,nullptr,&device);
    if(nativeGeneratedCommands && (createResult==VK_ERROR_EXTENSION_NOT_PRESENT || createResult==VK_ERROR_FEATURE_NOT_PRESENT)) {
        // Older translation layers may enumerate a driver extension they
        // cannot create. Keep the already supported renderer in that case.
        nativeGeneratedCommands=false;deviceCreate.pNext=originalFeatureChain;
        deviceExtensions.erase(std::remove_if(deviceExtensions.begin(),deviceExtensions.end(),[](const char* name) {
            return std::strcmp(name,VK_EXT_DEVICE_GENERATED_COMMANDS_EXTENSION_NAME)==0 ||
                std::strcmp(name,VK_KHR_MAINTENANCE_5_EXTENSION_NAME)==0;}),deviceExtensions.end());
        deviceCreate.enabledExtensionCount=static_cast<std::uint32_t>(deviceExtensions.size());
        deviceCreate.ppEnabledExtensionNames=deviceExtensions.data();
        platform::RecordSessionEvent("renderer.gpu_commands.fallback","Device creation rejected optional generated commands");
        createResult=vkCreateDevice(physical,&deviceCreate,nullptr,&device);
    }
    vkRequired(createResult,"vkCreateDevice");vkGetDeviceQueue(device,queueFamily,0,&queue);
    if(nativeGeneratedCommands) {
        getBufferAddress=reinterpret_cast<PFN_vkGetBufferDeviceAddress>(vkGetDeviceProcAddr(device,"vkGetBufferDeviceAddress"));
        createGeneratedLayout=reinterpret_cast<PFN_vkCreateIndirectCommandsLayoutEXT>(vkGetDeviceProcAddr(device,"vkCreateIndirectCommandsLayoutEXT"));
        destroyGeneratedLayout=reinterpret_cast<PFN_vkDestroyIndirectCommandsLayoutEXT>(vkGetDeviceProcAddr(device,"vkDestroyIndirectCommandsLayoutEXT"));
        createGeneratedSet=reinterpret_cast<PFN_vkCreateIndirectExecutionSetEXT>(vkGetDeviceProcAddr(device,"vkCreateIndirectExecutionSetEXT"));
        destroyGeneratedSet=reinterpret_cast<PFN_vkDestroyIndirectExecutionSetEXT>(vkGetDeviceProcAddr(device,"vkDestroyIndirectExecutionSetEXT"));
        updateGeneratedSet=reinterpret_cast<PFN_vkUpdateIndirectExecutionSetPipelineEXT>(vkGetDeviceProcAddr(device,"vkUpdateIndirectExecutionSetPipelineEXT"));
        generatedMemoryRequirements=reinterpret_cast<PFN_vkGetGeneratedCommandsMemoryRequirementsEXT>(vkGetDeviceProcAddr(device,"vkGetGeneratedCommandsMemoryRequirementsEXT"));
        executeGeneratedCommands=reinterpret_cast<PFN_vkCmdExecuteGeneratedCommandsEXT>(vkGetDeviceProcAddr(device,"vkCmdExecuteGeneratedCommandsEXT"));
        preprocessGeneratedCommands=reinterpret_cast<PFN_vkCmdPreprocessGeneratedCommandsEXT>(vkGetDeviceProcAddr(device,"vkCmdPreprocessGeneratedCommandsEXT"));
        if(!(getBufferAddress && createGeneratedLayout && destroyGeneratedLayout && createGeneratedSet && destroyGeneratedSet &&
            updateGeneratedSet && generatedMemoryRequirements && executeGeneratedCommands && preprocessGeneratedCommands)) {
            nativeGeneratedCommands=false;
            platform::RecordSessionEvent("renderer.gpu_commands.fallback","Optional generated-command entry points are incomplete");
        }
    }
    char generatedDetail[192]{};std::snprintf(generatedDetail,sizeof(generatedDetail),
        "enabled=%u max_pipelines=%u max_sequences=%u count_token=%u",nativeGeneratedCommands?1u:0u,
        generatedProperties.maxIndirectPipelineCount,generatedProperties.maxIndirectSequenceCount,
        generatedProperties.deviceGeneratedCommandsMultiDrawIndirectCount);
    platform::RecordSessionEvent("renderer.gpu_commands",generatedDetail);
    VkPipelineCacheCreateInfo cacheCreate{};cacheCreate.sType=VK_STRUCTURE_TYPE_PIPELINE_CACHE_CREATE_INFO;
    const auto cachedPipelineBytes=ReadPipelineCache(properties);
    cacheCreate.initialDataSize=cachedPipelineBytes.size();cacheCreate.pInitialData=cachedPipelineBytes.data();
    auto cacheResult=vkCreatePipelineCache(device,&cacheCreate,nullptr,&pipelineCache);
    if(cacheResult!=VK_SUCCESS && !cachedPipelineBytes.empty()) {
        cacheCreate.initialDataSize=0;cacheCreate.pInitialData=nullptr;
        cacheResult=vkCreatePipelineCache(device,&cacheCreate,nullptr,&pipelineCache);
    }
    vkRequired(cacheResult,"vkCreatePipelineCache");
    if(timestampValidBits && timestampValidBits<=64 && properties.limits.timestampPeriod>0.0f) {
        VkQueryPoolCreateInfo queries{};queries.sType=VK_STRUCTURE_TYPE_QUERY_POOL_CREATE_INFO;
        queries.queryType=VK_QUERY_TYPE_TIMESTAMP;queries.queryCount=2;
        vkRequired(vkCreateQueryPool(device,&queries,nullptr,&timestampQueries),"vkCreateQueryPool(timestamps)");
    }

    VkCommandPoolCreateInfo pool{};pool.sType=VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO;
    pool.flags=VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;pool.queueFamilyIndex=queueFamily;
    vkRequired(vkCreateCommandPool(device,&pool,nullptr,&commandPool),"vkCreateCommandPool");
    VkCommandBufferAllocateInfo commandAllocation{};commandAllocation.sType=VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
    commandAllocation.commandPool=commandPool;commandAllocation.level=VK_COMMAND_BUFFER_LEVEL_PRIMARY;commandAllocation.commandBufferCount=1;
    vkRequired(vkAllocateCommandBuffers(device,&commandAllocation,&commands),"vkAllocateCommandBuffers");
    VkFenceCreateInfo fenceCreate{};fenceCreate.sType=VK_STRUCTURE_TYPE_FENCE_CREATE_INFO;fenceCreate.flags=VK_FENCE_CREATE_SIGNALED_BIT;
    vkRequired(vkCreateFence(device,&fenceCreate,nullptr,&fence),"vkCreateFence");
    VkAttachmentDescription attachments[2]{};
    attachments[0].format=VK_FORMAT_R8G8B8A8_UNORM;attachments[0].samples=VK_SAMPLE_COUNT_1_BIT;
    attachments[0].loadOp=VK_ATTACHMENT_LOAD_OP_CLEAR;attachments[0].storeOp=VK_ATTACHMENT_STORE_OP_STORE;
    attachments[0].stencilLoadOp=VK_ATTACHMENT_LOAD_OP_DONT_CARE;attachments[0].stencilStoreOp=VK_ATTACHMENT_STORE_OP_DONT_CARE;
    attachments[0].initialLayout=VK_IMAGE_LAYOUT_UNDEFINED;attachments[0].finalLayout=VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
    attachments[1].format=VK_FORMAT_D32_SFLOAT;attachments[1].samples=VK_SAMPLE_COUNT_1_BIT;
    attachments[1].loadOp=VK_ATTACHMENT_LOAD_OP_CLEAR;attachments[1].storeOp=VK_ATTACHMENT_STORE_OP_STORE;
    attachments[1].stencilLoadOp=VK_ATTACHMENT_LOAD_OP_DONT_CARE;attachments[1].stencilStoreOp=VK_ATTACHMENT_STORE_OP_DONT_CARE;
    attachments[1].initialLayout=VK_IMAGE_LAYOUT_UNDEFINED;attachments[1].finalLayout=VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL;
    VkAttachmentReference colorReference{0,VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL},depthReference{1,VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL};
    VkSubpassDescription subpass{};subpass.pipelineBindPoint=VK_PIPELINE_BIND_POINT_GRAPHICS;
    subpass.colorAttachmentCount=1;subpass.pColorAttachments=&colorReference;subpass.pDepthStencilAttachment=&depthReference;
    VkSubpassDependency dependencies[2]{};
    dependencies[0].srcSubpass=VK_SUBPASS_EXTERNAL;dependencies[0].dstSubpass=0;
    // Framebuffers/pipelines are shared by clear, resume and preserved
    // passes. Compatibility includes dependencies, so all three use the
    // same complete union; only their allowed load/store/layouts differ.
    dependencies[0].srcStageMask=VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT|VK_PIPELINE_STAGE_TRANSFER_BIT|
        VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT|VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT|VK_PIPELINE_STAGE_LATE_FRAGMENT_TESTS_BIT;
    dependencies[0].srcAccessMask=VK_ACCESS_SHADER_READ_BIT|VK_ACCESS_TRANSFER_READ_BIT|VK_ACCESS_TRANSFER_WRITE_BIT|
        VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT|VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT;
    dependencies[0].dstStageMask=VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT|
        VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT|VK_PIPELINE_STAGE_LATE_FRAGMENT_TESTS_BIT;
    dependencies[0].dstAccessMask=VK_ACCESS_COLOR_ATTACHMENT_READ_BIT|VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT|
        VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_READ_BIT|VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT;
    dependencies[1].srcSubpass=0;dependencies[1].dstSubpass=VK_SUBPASS_EXTERNAL;
    dependencies[1].srcStageMask=VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT|
        VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT|VK_PIPELINE_STAGE_LATE_FRAGMENT_TESTS_BIT;
    dependencies[1].srcAccessMask=VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT|VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT;
    dependencies[1].dstStageMask=VK_PIPELINE_STAGE_TRANSFER_BIT;dependencies[1].dstAccessMask=VK_ACCESS_TRANSFER_READ_BIT;
    VkRenderPassCreateInfo pass{};pass.sType=VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO;pass.attachmentCount=2;pass.pAttachments=attachments;
    pass.subpassCount=1;pass.pSubpasses=&subpass;pass.dependencyCount=2;pass.pDependencies=dependencies;
    vkRequired(vkCreateRenderPass(device,&pass,nullptr,&renderPass),"vkCreateRenderPass");
    // Mirror and cube-face targets sample only color. Depth is private
    // to this single pass and is cleared on its next use.
    attachments[1].storeOp=VK_ATTACHMENT_STORE_OP_DONT_CARE;
    vkRequired(vkCreateRenderPass(device,&pass,nullptr,&auxiliaryRenderPass),
        "vkCreateRenderPass(auxiliary color with transient depth)");
    attachments[1].storeOp=VK_ATTACHMENT_STORE_OP_STORE;
    // Resume the original attachments after reading scene Z for effects.
    // The multisampled attachments likewise survive this explicit boundary.
    attachments[0].loadOp=attachments[1].loadOp=VK_ATTACHMENT_LOAD_OP_LOAD;
    attachments[0].initialLayout=VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
    attachments[1].initialLayout=VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL;
    vkRequired(vkCreateRenderPass(device,&pass,nullptr,&resumeRenderPass),"vkCreateRenderPass(resume source effects)");
    attachments[1].loadOp=VK_ATTACHMENT_LOAD_OP_CLEAR;
    attachments[1].initialLayout=VK_IMAGE_LAYOUT_UNDEFINED;
    // PAL target14 is updated partially, without a frame clear. This
    // compatible render pass retains every unmodified texel between updates.
    attachments[0].loadOp=VK_ATTACHMENT_LOAD_OP_LOAD;
    attachments[0].initialLayout=VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    vkRequired(vkCreateRenderPass(device,&pass,nullptr,&preserveRenderPass),"vkCreateRenderPass(preserve target)");
    // A color-only final pass leaves the scene depth attachment intact for
    // the source's delayed Sun visibility readback on the next frame.
    attachments[0].loadOp=VK_ATTACHMENT_LOAD_OP_DONT_CARE;
    attachments[0].initialLayout=VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
    subpass.pDepthStencilAttachment=nullptr;pass.attachmentCount=1;
    // A later focus invocation can clear an image sampled by its preceding
    // composite. Preserve that read-before-write dependency in BOTH compatible
    // color-only passes; the antialiasing source also retains transfer reads.
    dependencies[0].srcStageMask=VK_PIPELINE_STAGE_TRANSFER_BIT|VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT;
    dependencies[0].srcAccessMask=VK_ACCESS_TRANSFER_READ_BIT|VK_ACCESS_SHADER_READ_BIT;
    dependencies[0].dstStageMask=VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
    dependencies[0].dstAccessMask=VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
    vkRequired(vkCreateRenderPass(device,&pass,nullptr,&postProcessRenderPass),"vkCreateRenderPass(PC antialiasing)");
    // The half-size tap image is color-only. Keep the same subpass and
    // dependencies as the existing one-sample postprocess pipeline, with
    // an actual black/alpha-one CLEAR instead of undefined initial pixels.
    attachments[0].loadOp=VK_ATTACHMENT_LOAD_OP_CLEAR;
    attachments[0].initialLayout=VK_IMAGE_LAYOUT_UNDEFINED;
    VkRenderPass focusClear{};
    try {
        vkRequired(vkCreateRenderPass(device,&pass,nullptr,&focusClear),"vkCreateRenderPass(focus color clear)");
    }catch(...) {if(focusClear)vkDestroyRenderPass(device,focusClear,nullptr);throw;}
    focusBlurRenderPass=focusClear;
    if(samples!=VK_SAMPLE_COUNT_1_BIT) {
        // Resolve color and source Z independently. Multisampled scene Z
        // must never be copied as if it were a one-sample D32 image: the
        // original delayed Sun tile reads the real sample-zero resolve.
        const auto createRenderPass2=reinterpret_cast<PFN_vkCreateRenderPass2>(
            vkGetInstanceProcAddr(instance,coreDepthResolve ? "vkCreateRenderPass2":"vkCreateRenderPass2KHR"));
        Require(createRenderPass2,"Vulkan multisample render-pass entry point is unavailable");
        VkAttachmentDescription2 multisampled[4]{};
        for(auto& attachment:multisampled) {
            attachment.sType=VK_STRUCTURE_TYPE_ATTACHMENT_DESCRIPTION_2;
            attachment.stencilLoadOp=VK_ATTACHMENT_LOAD_OP_DONT_CARE;
            attachment.stencilStoreOp=VK_ATTACHMENT_STORE_OP_DONT_CARE;
            attachment.initialLayout=VK_IMAGE_LAYOUT_UNDEFINED;
        }
        multisampled[0].format=multisampled[2].format=VK_FORMAT_R8G8B8A8_UNORM;
        multisampled[1].format=multisampled[3].format=VK_FORMAT_D32_SFLOAT;
        multisampled[0].samples=multisampled[1].samples=samples;
        multisampled[2].samples=multisampled[3].samples=VK_SAMPLE_COUNT_1_BIT;
        multisampled[0].loadOp=multisampled[1].loadOp=VK_ATTACHMENT_LOAD_OP_CLEAR;
        multisampled[2].loadOp=multisampled[3].loadOp=VK_ATTACHMENT_LOAD_OP_DONT_CARE;
        multisampled[0].storeOp=multisampled[1].storeOp=VK_ATTACHMENT_STORE_OP_STORE;
        multisampled[2].storeOp=multisampled[3].storeOp=VK_ATTACHMENT_STORE_OP_STORE;
        multisampled[0].finalLayout=VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
        multisampled[2].finalLayout=VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
        multisampled[1].finalLayout=multisampled[3].finalLayout=VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL;
        VkAttachmentReference2 references[4]{};
        for(std::uint32_t i=0;i<4;++i) {
            references[i].sType=VK_STRUCTURE_TYPE_ATTACHMENT_REFERENCE_2;references[i].attachment=i;
            references[i].layout=i&1u ? VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL:VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
            references[i].aspectMask=i&1u ? VK_IMAGE_ASPECT_DEPTH_BIT:VK_IMAGE_ASPECT_COLOR_BIT;
        }
        VkSubpassDescriptionDepthStencilResolve resolve{};
        resolve.sType=VK_STRUCTURE_TYPE_SUBPASS_DESCRIPTION_DEPTH_STENCIL_RESOLVE;
        resolve.depthResolveMode=VK_RESOLVE_MODE_SAMPLE_ZERO_BIT;resolve.stencilResolveMode=VK_RESOLVE_MODE_NONE;
        resolve.pDepthStencilResolveAttachment=references+3;
        VkSubpassDescription2 multisampleSubpass{};multisampleSubpass.sType=VK_STRUCTURE_TYPE_SUBPASS_DESCRIPTION_2;
        multisampleSubpass.pNext=&resolve;multisampleSubpass.pipelineBindPoint=VK_PIPELINE_BIND_POINT_GRAPHICS;
        multisampleSubpass.colorAttachmentCount=1;multisampleSubpass.pColorAttachments=references;
        multisampleSubpass.pDepthStencilAttachment=references+1;multisampleSubpass.pResolveAttachments=references+2;
        VkSubpassDependency2 multisampleDependencies[2]{};
        for(auto& dependency:multisampleDependencies)dependency.sType=VK_STRUCTURE_TYPE_SUBPASS_DEPENDENCY_2;
        multisampleDependencies[0].srcSubpass=VK_SUBPASS_EXTERNAL;multisampleDependencies[0].dstSubpass=0;
        multisampleDependencies[0].srcStageMask=VK_PIPELINE_STAGE_TRANSFER_BIT|VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT|
            VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT|VK_PIPELINE_STAGE_LATE_FRAGMENT_TESTS_BIT;
        multisampleDependencies[0].srcAccessMask=VK_ACCESS_TRANSFER_READ_BIT|
            VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT|VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT;
        multisampleDependencies[0].dstStageMask=VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT|
            VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT|VK_PIPELINE_STAGE_LATE_FRAGMENT_TESTS_BIT;
        multisampleDependencies[0].dstAccessMask=VK_ACCESS_COLOR_ATTACHMENT_READ_BIT|VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT|
            VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_READ_BIT|VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT;
        multisampleDependencies[1].srcSubpass=0;multisampleDependencies[1].dstSubpass=VK_SUBPASS_EXTERNAL;
        multisampleDependencies[1].srcStageMask=VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT|VK_PIPELINE_STAGE_LATE_FRAGMENT_TESTS_BIT;
        multisampleDependencies[1].srcAccessMask=VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT|VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT;
        multisampleDependencies[1].dstStageMask=VK_PIPELINE_STAGE_TRANSFER_BIT;
        multisampleDependencies[1].dstAccessMask=VK_ACCESS_TRANSFER_READ_BIT;
        VkRenderPassCreateInfo2 multisamplePass{};multisamplePass.sType=VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO_2;
        multisamplePass.attachmentCount=4;multisamplePass.pAttachments=multisampled;
        multisamplePass.subpassCount=1;multisamplePass.pSubpasses=&multisampleSubpass;
        multisamplePass.dependencyCount=2;multisamplePass.pDependencies=multisampleDependencies;
        vkRequired(createRenderPass2(device,&multisamplePass,nullptr,&multisampleRenderPass),"vkCreateRenderPass2(MSAA color and depth resolve)");
        multisampled[0].loadOp=multisampled[1].loadOp=VK_ATTACHMENT_LOAD_OP_LOAD;
        for(auto& attachment:multisampled)attachment.initialLayout=attachment.finalLayout;
        vkRequired(createRenderPass2(device,&multisamplePass,nullptr,&resumeMultisampleRenderPass),"vkCreateRenderPass2(resume MSAA source effects)");
    }
    CreateDepthSamplingPass();
    VkDescriptorSetLayoutBinding bindings[3]{};
    for(std::uint32_t i=0;i<3;++i) {
        bindings[i].binding=i;bindings[i].descriptorType=VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
        bindings[i].descriptorCount=1;bindings[i].stageFlags=VK_SHADER_STAGE_FRAGMENT_BIT;
    }
    VkDescriptorSetLayoutCreateInfo layout{};layout.sType=VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
    layout.bindingCount=3;layout.pBindings=bindings;
    vkRequired(vkCreateDescriptorSetLayout(device,&layout,nullptr,&descriptorLayout),"vkCreateDescriptorSetLayout");
    VkDescriptorPoolSize poolSize{VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,12288};
    VkDescriptorPoolCreateInfo descriptorCreate{};descriptorCreate.sType=VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
    descriptorCreate.flags=VK_DESCRIPTOR_POOL_CREATE_FREE_DESCRIPTOR_SET_BIT;
    descriptorCreate.maxSets=4096;descriptorCreate.poolSizeCount=1;descriptorCreate.pPoolSizes=&poolSize;
    vkRequired(vkCreateDescriptorPool(device,&descriptorCreate,nullptr,&descriptorPool),"vkCreateDescriptorPool");
    // A separate small frame table avoids a new draw/push-constant boundary
    // for every letter and adds only one32-bit index to a native vertex.
    const VkDescriptorSetLayoutBinding frameBinding{0,VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,1,
        VK_SHADER_STAGE_FRAGMENT_BIT|VK_SHADER_STAGE_VERTEX_BIT,nullptr};
    VkDescriptorSetLayoutCreateInfo frameLayout{};frameLayout.sType=VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
    frameLayout.bindingCount=1;frameLayout.pBindings=&frameBinding;
    vkRequired(vkCreateDescriptorSetLayout(device,&frameLayout,nullptr,&frameDescriptorLayout),"vkCreateDescriptorSetLayout(glyph bounds)");
    const VkDescriptorPoolSize framePoolSize{VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,1};
    VkDescriptorPoolCreateInfo framePool{};framePool.sType=VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
    framePool.maxSets=1;framePool.poolSizeCount=1;framePool.pPoolSizes=&framePoolSize;
    vkRequired(vkCreateDescriptorPool(device,&framePool,nullptr,&frameDescriptorPool),"vkCreateDescriptorPool(glyph bounds)");
    VkDescriptorSetAllocateInfo frameSet{};frameSet.sType=VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
    frameSet.descriptorPool=frameDescriptorPool;frameSet.descriptorSetCount=1;frameSet.pSetLayouts=&frameDescriptorLayout;
    vkRequired(vkAllocateDescriptorSets(device,&frameSet,&frameDescriptor),"vkAllocateDescriptorSets(glyph bounds)");
    VkPushConstantRange push{};
    push.stageFlags=VK_SHADER_STAGE_FRAGMENT_BIT|VK_SHADER_STAGE_VERTEX_BIT;
    push.size=static_cast<std::uint32_t>(sizeof(VkNativeDrawPush));
    Require(properties.limits.maxPushConstantsSize>=push.size,
        "Native GPU transform exceeds physical device push constant range");
    VkPipelineLayoutCreateInfo pipelineCreate{};pipelineCreate.sType=VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
    if(batchTextureCapacity) {
        const VkDescriptorSetLayoutBinding binding{0,VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,
            batchTextureCapacity*3u,VK_SHADER_STAGE_FRAGMENT_BIT,nullptr};
        const VkDescriptorBindingFlags flags=VK_DESCRIPTOR_BINDING_PARTIALLY_BOUND_BIT;
        VkDescriptorSetLayoutBindingFlagsCreateInfo bindingFlags{};
        bindingFlags.sType=VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_BINDING_FLAGS_CREATE_INFO;
        bindingFlags.bindingCount=1;bindingFlags.pBindingFlags=&flags;
        VkDescriptorSetLayoutCreateInfo batchLayout{};
        batchLayout.sType=VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
        batchLayout.pNext=&bindingFlags;batchLayout.bindingCount=1;batchLayout.pBindings=&binding;
        vkRequired(vkCreateDescriptorSetLayout(device,&batchLayout,nullptr,&batchTextureLayout),
            "vkCreateDescriptorSetLayout(batch textures)");
    }
    const VkDescriptorSetLayout layouts[]={descriptorLayout,frameDescriptorLayout,batchTextureLayout};
    pipelineCreate.setLayoutCount=batchTextureLayout ? 3u:2u;
    pipelineCreate.pSetLayouts=layouts;pipelineCreate.pushConstantRangeCount=1;pipelineCreate.pPushConstantRanges=&push;
    vkRequired(vkCreatePipelineLayout(device,&pipelineCreate,nullptr,&pipelineLayout),"vkCreatePipelineLayout");
    {
        VkDescriptorSetLayoutBinding trackBindings[4]{};
        for(std::uint32_t index=0;index<4;++index)trackBindings[index]={index,VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,1,VK_SHADER_STAGE_FRAGMENT_BIT,nullptr};
        VkDescriptorSetLayoutCreateInfo trackLayoutCreate{};trackLayoutCreate.sType=VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
        trackLayoutCreate.bindingCount=4;trackLayoutCreate.pBindings=trackBindings;
        vkRequired(vkCreateDescriptorSetLayout(device,&trackLayoutCreate,nullptr,&trackDescriptorLayout),"vkCreateDescriptorSetLayout(PC track)");
        const VkDescriptorPoolSize size{VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,32768};
        VkDescriptorPoolCreateInfo trackPoolCreate{};trackPoolCreate.sType=VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
        trackPoolCreate.maxSets=8192;trackPoolCreate.poolSizeCount=1;trackPoolCreate.pPoolSizes=&size;
        vkRequired(vkCreateDescriptorPool(device,&trackPoolCreate,nullptr,&trackDescriptorPool),"vkCreateDescriptorPool(PC track)");
        push.size=sizeof(VkTrackDrawPush);Require(properties.limits.maxPushConstantsSize>=push.size,"Source track fog push exceeds physical device range");
        pipelineCreate.setLayoutCount=1;pipelineCreate.pSetLayouts=&trackDescriptorLayout;
        vkRequired(vkCreatePipelineLayout(device,&pipelineCreate,nullptr,&trackPipelineLayout),"vkCreatePipelineLayout(PC track)");
    }

    auto shader=[&](const std::uint32_t* words,std::size_t bytes,VkShaderModule& result) {
        VkShaderModuleCreateInfo module{};module.sType=VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO;module.codeSize=bytes;module.pCode=words;
        vkRequired(vkCreateShaderModule(device,&module,nullptr,&result),"vkCreateShaderModule");
    };
    shader(vulkanTrackVertexSPIRV,sizeof(vulkanTrackVertexSPIRV),trackVertexShader);
    shader(vulkanTrackFragmentSPIRV,sizeof(vulkanTrackFragmentSPIRV),trackFragmentShader);
    shader(vulkanVertexSPIRV,sizeof(vulkanVertexSPIRV),vertexShader);
    shader(vulkanParticleVertexSPIRV,sizeof(vulkanParticleVertexSPIRV),particleVertexShader);
    shader(vulkanFragmentSPIRV,sizeof(vulkanFragmentSPIRV),fragmentShader);
    shader(vulkanScreenLinearFragmentSPIRV,sizeof(vulkanScreenLinearFragmentSPIRV),screenLinearFragmentShader);
    if(batchTextureCapacity) {
        shader(vulkanBatchVertexSPIRV,sizeof(vulkanBatchVertexSPIRV),batchVertexShader);
        shader(vulkanBatchFragmentSPIRV,sizeof(vulkanBatchFragmentSPIRV),batchFragmentShader);
    }
    char batchDetail[80]{};
    std::snprintf(batchDetail,sizeof(batchDetail),"multi_draw=%u textures_per_table=%u",
        nativeMultiDraw?1u:0u,batchTextureCapacity);
    platform::RecordSessionEvent("renderer.material_batching",batchDetail);
    bool windowOwner=false;
#ifdef _WIN32
    windowOwner=options.nativeWindow && options.presentationOnWindowThread &&
        GetWindowThreadProcessId(static_cast<HWND>(options.nativeWindow),nullptr)==GetCurrentThreadId();
#endif
    queueDispatch=std::make_unique<VkNativeQueueDispatch>(device,queue,queueFamily,options.nativeWindow!=nullptr,presentFenceSync,windowOwner);
    CreateTargets();
    char queueDetail[320]{};
    std::snprintf(queueDetail,sizeof(queueDetail),"dedicated=%u full_wsi_owner=1 max_outstanding=2 accepted_present_counter=1 cached_present_gpu_submit=0 spsc_mailbox=%u present_fence_sync=%u retire_group=64 queue_on_window_thread=%u acquire_host_fences=1 acquire_policy=current_image_ready",
        windowOwner?0u:1u,windowOwner?0u:1u,presentFenceSync?1u:0u,windowOwner?1u:0u);
    platform::RecordSessionEvent("renderer.queue_owner",queueDetail);
}

void EcstasyVulkanDevice::Storage::CreateTargets()
{
    if (surface) {
        VkSurfaceCapabilitiesKHR capabilities{};vkRequired(vkGetPhysicalDeviceSurfaceCapabilitiesKHR(physical,surface,&capabilities),"vkGetPhysicalDeviceSurfaceCapabilitiesKHR");
        Require((capabilities.supportedUsageFlags&VK_IMAGE_USAGE_TRANSFER_DST_BIT)!=0,"Window surface cannot receive a Vulkan transfer");
        std::uint32_t count{};vkRequired(vkGetPhysicalDeviceSurfaceFormatsKHR(physical,surface,&count,nullptr),"vkGetPhysicalDeviceSurfaceFormatsKHR");
        std::vector<VkSurfaceFormatKHR> formats(count);vkRequired(vkGetPhysicalDeviceSurfaceFormatsKHR(physical,surface,&count,formats.data()),"vkGetPhysicalDeviceSurfaceFormatsKHR");
        Require(!formats.empty(),"Window surface offers no Vulkan formats");auto selected=formats.front();
        for (const auto& format:formats)if (format.format==VK_FORMAT_B8G8R8A8_UNORM || format.format==VK_FORMAT_R8G8B8A8_UNORM) {selected=format;break;}
        if (selected.format==VK_FORMAT_UNDEFINED)selected.format=VK_FORMAT_B8G8R8A8_UNORM;
        VkExtent2D extent{options.width,options.height};
        if(capabilities.currentExtent.width!=std::numeric_limits<std::uint32_t>::max())extent=capabilities.currentExtent;
        else {
            extent.width=std::clamp(extent.width,capabilities.minImageExtent.width,capabilities.maxImageExtent.width);
            extent.height=std::clamp(extent.height,capabilities.minImageExtent.height,capabilities.maxImageExtent.height);
        }
        Require(extent.width && extent.height,"Cannot recreate a Vulkan swapchain while the window is minimized");
        presentationExtent=extent;
        if(!options.fixedRenderExtent){options.width=extent.width;options.height=extent.height;}
        std::uint32_t images=capabilities.minImageCount+1;
        if(capabilities.maxImageCount)images=std::min(images,capabilities.maxImageCount);
        VkSwapchainCreateInfoKHR create{};create.sType=VK_STRUCTURE_TYPE_SWAPCHAIN_CREATE_INFO_KHR;
        create.surface=surface;create.minImageCount=images;create.imageFormat=selected.format;create.imageColorSpace=selected.colorSpace;
        create.imageExtent=extent;create.imageArrayLayers=1;create.imageUsage=VK_IMAGE_USAGE_TRANSFER_DST_BIT;
        create.imageSharingMode=VK_SHARING_MODE_EXCLUSIVE;create.preTransform=capabilities.currentTransform;
        const VkCompositeAlphaFlagBitsKHR alphas[]={VK_COMPOSITE_ALPHA_OPAQUE_BIT_KHR,VK_COMPOSITE_ALPHA_PRE_MULTIPLIED_BIT_KHR,
            VK_COMPOSITE_ALPHA_POST_MULTIPLIED_BIT_KHR,VK_COMPOSITE_ALPHA_INHERIT_BIT_KHR};
        for(auto alpha:alphas)if(capabilities.supportedCompositeAlpha&alpha) {create.compositeAlpha=alpha;break;}
        // Per-image content is retained across expose/occlusion. Do not allow
        // WSI to discard hidden pixels which a later cached present needs.
        create.presentMode=VK_PRESENT_MODE_FIFO_KHR;create.clipped=VK_FALSE;
        if(!options.vsync) {
            std::uint32_t modesCount{};
            vkRequired(vkGetPhysicalDeviceSurfacePresentModesKHR(physical,surface,&modesCount,nullptr),"vkGetPhysicalDeviceSurfacePresentModesKHR");
            std::vector<VkPresentModeKHR> modes(modesCount);
            vkRequired(vkGetPhysicalDeviceSurfacePresentModesKHR(physical,surface,&modesCount,modes.data()),"vkGetPhysicalDeviceSurfacePresentModesKHR");
            if(options.preferMailboxPresentation && std::find(modes.begin(),modes.end(),VK_PRESENT_MODE_MAILBOX_KHR)!=modes.end())create.presentMode=VK_PRESENT_MODE_MAILBOX_KHR;
            else if(std::find(modes.begin(),modes.end(),VK_PRESENT_MODE_IMMEDIATE_KHR)!=modes.end())create.presentMode=VK_PRESENT_MODE_IMMEDIATE_KHR;
            else if(std::find(modes.begin(),modes.end(),VK_PRESENT_MODE_MAILBOX_KHR)!=modes.end())create.presentMode=VK_PRESENT_MODE_MAILBOX_KHR;
            else throw std::runtime_error("This surface supports only synchronized FIFO presentation");
        }
        std::uint32_t selectedMinimum=capabilities.minImageCount;
        if(surfaceModeCapabilities) {
            VkSurfacePresentModeEXT mode{};mode.sType=VK_STRUCTURE_TYPE_SURFACE_PRESENT_MODE_EXT;mode.presentMode=create.presentMode;
            VkPhysicalDeviceSurfaceInfo2KHR info{};info.sType=VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_SURFACE_INFO_2_KHR;
            info.surface=surface;info.pNext=&mode;
            VkSurfaceCapabilities2KHR limits{};limits.sType=VK_STRUCTURE_TYPE_SURFACE_CAPABILITIES_2_KHR;
            const auto query=reinterpret_cast<PFN_vkGetPhysicalDeviceSurfaceCapabilities2KHR>(
                vkGetInstanceProcAddr(instance,"vkGetPhysicalDeviceSurfaceCapabilities2KHR"));
            Require(query,"Surface-mode capability query is unavailable");
            vkRequired(query(physical,&info,&limits),"vkGetPhysicalDeviceSurfaceCapabilities2KHR(present mode)");
            selectedMinimum=std::max(selectedMinimum,limits.surfaceCapabilities.minImageCount);
            images=selectedMinimum+1;
            if(capabilities.maxImageCount)images=std::min(images,capabilities.maxImageCount);
            if(limits.surfaceCapabilities.maxImageCount)images=std::min(images,limits.surfaceCapabilities.maxImageCount);
            create.minImageCount=images;
        }
        vkRequired(vkCreateSwapchainKHR(device,&create,nullptr,&swapchain),"vkCreateSwapchainKHR");swapFormat=selected.format;
        nativePresentMode=create.presentMode;
        char modeDetail[160]{};
        std::snprintf(modeDetail,sizeof(modeDetail),"selected=%u vsync=%u prefer_mailbox=%u images_requested=%u mode_min_images=%u",static_cast<unsigned>(nativePresentMode),options.vsync?1u:0u,options.preferMailboxPresentation?1u:0u,images,selectedMinimum);
        platform::RecordSessionEvent("renderer.present_mode",modeDetail);
        vkRequired(vkGetSwapchainImagesKHR(device,swapchain,&count,nullptr),"vkGetSwapchainImagesKHR");swapImages.resize(count);
        vkRequired(vkGetSwapchainImagesKHR(device,swapchain,&count,swapImages.data()),"vkGetSwapchainImagesKHR");
    }
    CreateImage(color,options.width,options.height,VK_FORMAT_R8G8B8A8_UNORM,
        VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT|VK_IMAGE_USAGE_TRANSFER_SRC_BIT|VK_IMAGE_USAGE_SAMPLED_BIT,VK_IMAGE_ASPECT_COLOR_BIT);
    CreateImage(depth,options.width,options.height,VK_FORMAT_D32_SFLOAT,
        VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT|VK_IMAGE_USAGE_TRANSFER_SRC_BIT|VK_IMAGE_USAGE_SAMPLED_BIT,
        VK_IMAGE_ASPECT_DEPTH_BIT);
    const VkImageView resolvedViews[]={color.view,depth.view};
    std::array<VkImageView,4> multisampleViews{};
    if(samples!=VK_SAMPLE_COUNT_1_BIT) {
        CreateImage(multisampleColor,options.width,options.height,VK_FORMAT_R8G8B8A8_UNORM,
            VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT,VK_IMAGE_ASPECT_COLOR_BIT,1,samples);
        CreateImage(multisampleDepth,options.width,options.height,VK_FORMAT_D32_SFLOAT,
            VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT,VK_IMAGE_ASPECT_DEPTH_BIT,1,samples);
        multisampleViews={{multisampleColor.view,multisampleDepth.view,color.view,depth.view}};
    }
    VkFramebufferCreateInfo framebufferCreate{};framebufferCreate.sType=VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO;
    framebufferCreate.renderPass=multisampleRenderPass ? multisampleRenderPass:renderPass;
    framebufferCreate.attachmentCount=multisampleRenderPass ? 4u:2u;
    framebufferCreate.pAttachments=multisampleRenderPass ? multisampleViews.data():resolvedViews;
    framebufferCreate.width=options.width;framebufferCreate.height=options.height;framebufferCreate.layers=1;
    vkRequired(vkCreateFramebuffer(device,&framebufferCreate,nullptr,&framebuffer),"vkCreateFramebuffer");
    framebufferCreate.renderPass=postProcessRenderPass;framebufferCreate.attachmentCount=1;
    framebufferCreate.pAttachments=resolvedViews;
    vkRequired(vkCreateFramebuffer(device,&framebufferCreate,nullptr,&postProcessFramebuffer),"vkCreateFramebuffer(PC antialiasing)");
    // Color is retained, including its multisample coverage. Resolved Z is
    // sampled through a descriptor and is NOT an attachment of this pass.
    const VkImageView samplingViews[]={samples==VK_SAMPLE_COUNT_1_BIT ? color.view:multisampleColor.view,color.view};
    framebufferCreate.renderPass=depthSamplingRenderPass;
    framebufferCreate.attachmentCount=samples==VK_SAMPLE_COUNT_1_BIT ? 1u:2u;
    framebufferCreate.pAttachments=samplingViews;
    VkFramebuffer replacement{};
    try {
        vkRequired(vkCreateFramebuffer(device,&framebufferCreate,nullptr,&replacement),"vkCreateFramebuffer(depth sampling colors)");
    }catch(...) {if(replacement)vkDestroyFramebuffer(device,replacement,nullptr);throw;}
    depthSamplingFramebuffer=replacement;
    queueDispatch->ConfigurePresentation(swapchain,swapImages);
    hasFrame=false;
}

void EcstasyVulkanDevice::Storage::CreateDepthSamplingPass()
{
    VkAttachmentDescription attachments[2]{};
    auto& source=attachments[0];source.format=VK_FORMAT_R8G8B8A8_UNORM;source.samples=samples;
    source.loadOp=VK_ATTACHMENT_LOAD_OP_LOAD;source.storeOp=VK_ATTACHMENT_STORE_OP_STORE;
    source.stencilLoadOp=VK_ATTACHMENT_LOAD_OP_DONT_CARE;source.stencilStoreOp=VK_ATTACHMENT_STORE_OP_DONT_CARE;
    source.initialLayout=source.finalLayout=samples==VK_SAMPLE_COUNT_1_BIT ?
        VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL:VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
    auto& resolved=attachments[1];resolved=source;resolved.samples=VK_SAMPLE_COUNT_1_BIT;
    resolved.loadOp=VK_ATTACHMENT_LOAD_OP_DONT_CARE;
    resolved.initialLayout=resolved.finalLayout=VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
    const VkAttachmentReference colorReference{0,VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL};
    const VkAttachmentReference resolveReference{1,VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL};
    VkSubpassDescription subpass{};subpass.pipelineBindPoint=VK_PIPELINE_BIND_POINT_GRAPHICS;
    subpass.colorAttachmentCount=1;subpass.pColorAttachments=&colorReference;
    if(samples!=VK_SAMPLE_COUNT_1_BIT)subpass.pResolveAttachments=&resolveReference;
    VkSubpassDependency dependencies[2]{};
    auto& before=dependencies[0];before.srcSubpass=VK_SUBPASS_EXTERNAL;before.dstSubpass=0;
    before.srcStageMask=VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT|VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT|
        VK_PIPELINE_STAGE_TRANSFER_BIT;
    before.srcAccessMask=VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT|VK_ACCESS_SHADER_READ_BIT|VK_ACCESS_TRANSFER_READ_BIT;
    before.dstStageMask=VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT|VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT;
    before.dstAccessMask=VK_ACCESS_COLOR_ATTACHMENT_READ_BIT|VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT|VK_ACCESS_SHADER_READ_BIT;
    auto& after=dependencies[1];after.srcSubpass=0;after.dstSubpass=VK_SUBPASS_EXTERNAL;
    after.srcStageMask=VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT|VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT;
    after.srcAccessMask=VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT|VK_ACCESS_SHADER_READ_BIT;
    after.dstStageMask=VK_PIPELINE_STAGE_TRANSFER_BIT|VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT|
        VK_PIPELINE_STAGE_LATE_FRAGMENT_TESTS_BIT;
    after.dstAccessMask=VK_ACCESS_TRANSFER_READ_BIT|VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_READ_BIT|
        VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT;
    VkRenderPassCreateInfo create{};create.sType=VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO;
    create.attachmentCount=samples==VK_SAMPLE_COUNT_1_BIT ? 1u:2u;create.pAttachments=attachments;
    create.subpassCount=1;create.pSubpasses=&subpass;create.dependencyCount=2;create.pDependencies=dependencies;
    VkRenderPass replacement{};
    try {
        vkRequired(vkCreateRenderPass(device,&create,nullptr,&replacement),"vkCreateRenderPass(depth sampling colors)");
    }catch(...) {if(replacement)vkDestroyRenderPass(device,replacement,nullptr);throw;}
    depthSamplingRenderPass=replacement;
}

void EcstasyVulkanDevice::Storage::CreateSampledTarget(std::int32_t id,std::uint32_t width,std::uint32_t height)
{
    Require((id==0 || (id>=7 && id<=14)) && width && height,"Invalid original sampled render target");
    auto found=renderedTargets.find(id);
    if(found!=renderedTargets.end()) {
        if(found->second.width==width && found->second.height==height)return;
        // Reflection quality changes are applied from the target attachment
        // stage after the previous submission and recordings have retired.
        Require(id>=8 && !nativeSubmissionPending,"A live sampled target changed extent");
        Destroy(found->second);
        renderedTargets.erase(found);
    }
    auto& target=renderedTargets[id];target.width=width;target.height=height;
    try {
        if(id) {
            CreateImage(target.color,width,height,VK_FORMAT_R8G8B8A8_UNORM,VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT|
                VK_IMAGE_USAGE_TRANSFER_SRC_BIT|VK_IMAGE_USAGE_TRANSFER_DST_BIT|VK_IMAGE_USAGE_SAMPLED_BIT,VK_IMAGE_ASPECT_COLOR_BIT);
            CreateImage(target.depth,width,height,VK_FORMAT_D32_SFLOAT,VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT,VK_IMAGE_ASPECT_DEPTH_BIT);
            const VkImageView views[]={target.color.view,target.depth.view};
            VkFramebufferCreateInfo framebufferCreate{};framebufferCreate.sType=VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO;
            framebufferCreate.renderPass=renderPass;framebufferCreate.attachmentCount=2;framebufferCreate.pAttachments=views;
            framebufferCreate.width=width;framebufferCreate.height=height;framebufferCreate.layers=1;
            vkRequired(vkCreateFramebuffer(device,&framebufferCreate,nullptr,&target.framebuffer),"vkCreateFramebuffer(original target)");
        }
        // Only source14 and the preceding display have historical readers.
        // No stale image is copied into an authored TextureInfo resource.
        if(id==0 || id==14)CreateImage(target.previous,width,height,VK_FORMAT_R8G8B8A8_UNORM,
            VK_IMAGE_USAGE_TRANSFER_DST_BIT|VK_IMAGE_USAGE_SAMPLED_BIT,VK_IMAGE_ASPECT_COLOR_BIT);
        if(id>=8) {
            // PAL106E24/106EF0 enable FBA for all six environment faces and
            // the mapped image. UpdateGifTags106200..106260 submits that
            // target+4C value to FBA_1/2; target+40 is instead ZBUF.ZMSK.
            // Their PSMCT16 alpha bit is therefore always set. TEXA1086E8
            // expands it to128 even where an opaque sky wrote source alpha0.
            // Preserve that sampled alpha without changing attachment RGB.
            VkImageViewCreateInfo view{};view.sType=VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
            view.viewType=VK_IMAGE_VIEW_TYPE_2D;view.format=VK_FORMAT_R8G8B8A8_UNORM;
            view.components.a=VK_COMPONENT_SWIZZLE_ONE;
            view.subresourceRange={VK_IMAGE_ASPECT_COLOR_BIT,0,1,0,1};
            view.image=target.color.image;
            vkRequired(vkCreateImageView(device,&view,nullptr,&target.reflectionSampleView),"vkCreateImageView(environment sample)");
            if(id==14) {
                view.image=target.previous.image;
                vkRequired(vkCreateImageView(device,&view,nullptr,&target.previousReflectionSampleView),"vkCreateImageView(environment history sample)");
            }
        }
        VkSamplerCreateInfo sampler{};sampler.sType=VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO;
        // UpdateGifTags105F4C/54/68/74: generated target mag1,min2,TFX0.
        sampler.magFilter=sampler.minFilter=options.textureFilter==EcstasyTextureFilter::Authored ? VK_FILTER_NEAREST:VK_FILTER_LINEAR;
        sampler.mipmapMode=VK_SAMPLER_MIPMAP_MODE_NEAREST;
        sampler.addressModeU=sampler.addressModeV=sampler.addressModeW=VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
        sampler.maxLod=0;
        vkRequired(vkCreateSampler(device,&sampler,nullptr,&target.sampler),"vkCreateSampler(original target)");
        sampler.magFilter=sampler.minFilter=VK_FILTER_LINEAR;
        vkRequired(vkCreateSampler(device,&sampler,nullptr,&target.magnifiedSampler),"vkCreateSampler(original target mag)");
        VkDescriptorPoolSize size{VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,6};
        VkDescriptorPoolCreateInfo pool{};pool.sType=VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
        pool.maxSets=2;pool.poolSizeCount=1;pool.pPoolSizes=&size;
        vkRequired(vkCreateDescriptorPool(device,&pool,nullptr,&target.descriptorPool),"vkCreateDescriptorPool(original target)");
        const auto descriptor=[&](VkImageView imageView,VkDescriptorSet& output) {
            if(!imageView)return;
            VkDescriptorSetAllocateInfo allocation{};allocation.sType=VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
            allocation.descriptorPool=target.descriptorPool;allocation.descriptorSetCount=1;allocation.pSetLayouts=&descriptorLayout;
            vkRequired(vkAllocateDescriptorSets(device,&allocation,&output),"vkAllocateDescriptorSets(original target)");
            const VkDescriptorImageInfo info[]={{target.sampler,imageView,VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL},
                {target.magnifiedSampler,imageView,VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL},
                {target.magnifiedSampler,imageView,VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL}};
            VkWriteDescriptorSet writes[3]{};
            for(std::uint32_t i=0;i<3;++i) {
                auto& write=writes[i];write.sType=VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;write.dstSet=output;
                write.dstBinding=i;write.descriptorCount=1;write.descriptorType=VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
                write.pImageInfo=info+i;
            }
            WriteDescriptors(3,writes);
        };
        descriptor(target.reflectionSampleView ? target.reflectionSampleView:target.color.view,target.descriptor);
        descriptor(target.previousReflectionSampleView ? target.previousReflectionSampleView:target.previous.view,target.previousDescriptor);
    }catch(...) {Destroy(target);renderedTargets.erase(id);throw;}
}

void EcstasyVulkanDevice::Storage::InitializeSampledTargets()
{
    // Native device allocations have no prior frame. Give their initial
    // untouched pixels defined black contents; subsequent frames retain the
    // actual rendered images and never substitute a CPU texture or cubemap.
    const VkClearColorValue black{};const VkImageSubresourceRange range{VK_IMAGE_ASPECT_COLOR_BIT,0,1,0,1};
    for(auto& entry:renderedTargets)if(!entry.second.initialized) {
        for(auto* image:{&entry.second.color,&entry.second.previous})if(image->image) {
            Barrier(image->image,VK_IMAGE_LAYOUT_UNDEFINED,VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,0,VK_ACCESS_TRANSFER_WRITE_BIT,
                VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT,VK_PIPELINE_STAGE_TRANSFER_BIT);
            vkCmdClearColorImage(commands,image->image,VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,&black,1,&range);
            Barrier(image->image,VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                VK_ACCESS_TRANSFER_WRITE_BIT,VK_ACCESS_SHADER_READ_BIT,VK_PIPELINE_STAGE_TRANSFER_BIT,VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT);
        }
    }
}

void EcstasyVulkanDevice::Storage::CreateFogDepth(bool direct)
{
    if(direct ? fogSourceDescriptor!=VK_NULL_HANDLE:fogDepth.descriptor!=VK_NULL_HANDLE)return;
    try {
        fogDepth.width=options.width;fogDepth.height=options.height;
        if(!fogDepth.sampler) {
            VkSamplerCreateInfo sampler{};sampler.sType=VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO;
            sampler.magFilter=sampler.minFilter=VK_FILTER_NEAREST;
            sampler.mipmapMode=VK_SAMPLER_MIPMAP_MODE_NEAREST;
            sampler.addressModeU=sampler.addressModeV=sampler.addressModeW=VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
            vkRequired(vkCreateSampler(device,&sampler,nullptr,&fogDepth.sampler),"vkCreateSampler(fog depth)");
            const VkDescriptorPoolSize size{VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,6};
            VkDescriptorPoolCreateInfo pool{};pool.sType=VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
            pool.maxSets=2;pool.poolSizeCount=1;pool.pPoolSizes=&size;
            vkRequired(vkCreateDescriptorPool(device,&pool,nullptr,&fogDepth.descriptorPool),"vkCreateDescriptorPool(fog depth)");
        }
        if(!direct && !fogDepth.color.image)CreateImage(fogDepth.color,options.width,options.height,VK_FORMAT_D32_SFLOAT,
            VK_IMAGE_USAGE_TRANSFER_DST_BIT|VK_IMAGE_USAGE_SAMPLED_BIT,VK_IMAGE_ASPECT_DEPTH_BIT);
        Require(!direct || depth.view,"Fog source depth has no retained view");
        VkDescriptorSet replacement{};
        VkDescriptorSetAllocateInfo allocation{};allocation.sType=VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
        allocation.descriptorPool=fogDepth.descriptorPool;allocation.descriptorSetCount=1;allocation.pSetLayouts=&descriptorLayout;
        vkRequired(vkAllocateDescriptorSets(device,&allocation,&replacement),"vkAllocateDescriptorSets(fog depth)");
        const VkDescriptorImageInfo image{fogDepth.sampler,direct ? depth.view:fogDepth.color.view,
            VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
        VkWriteDescriptorSet writes[3]{};
        for(std::uint32_t index=0;index<3;++index) {
            auto& write=writes[index];write.sType=VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
            write.dstSet=replacement;write.dstBinding=index;write.descriptorCount=1;
            write.descriptorType=VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;write.pImageInfo=&image;
        }
        WriteDescriptors(3,writes);
        if(direct)fogSourceDescriptor=replacement;
        else fogDepth.descriptor=replacement;
    }catch(...) {Destroy(fogDepth);fogSourceDescriptor=VK_NULL_HANDLE;throw;}
}

void EcstasyVulkanDevice::Storage::SetFogDepthReadable(bool readable)
{
    // Depth/stencil RESOLVE writes run at color output, unlike ordinary
    // depth tests/stores. Include both writers in the layout transition.
    if(readable)Barrier(depth.image,VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL,
        VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
        VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT|VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT,VK_ACCESS_SHADER_READ_BIT,
        VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT|VK_PIPELINE_STAGE_LATE_FRAGMENT_TESTS_BIT|VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT,
        VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT,VK_IMAGE_ASPECT_DEPTH_BIT);
    else Barrier(depth.image,VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL,
        VK_ACCESS_SHADER_READ_BIT,VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_READ_BIT|VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT|
            VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT,
        VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT,VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT|VK_PIPELINE_STAGE_LATE_FRAGMENT_TESTS_BIT|
            VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT,
        VK_IMAGE_ASPECT_DEPTH_BIT);
}

void EcstasyVulkanDevice::Storage::CopyFogDepth()
{
    // Copy the actual source stage's completed depth, including MSAA's
    // sample-zero resolve. Later fog/HUD draws cannot feed back into it.
    Barrier(depth.image,VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL,VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
        VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT|VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT,VK_ACCESS_TRANSFER_READ_BIT,
        VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT|VK_PIPELINE_STAGE_LATE_FRAGMENT_TESTS_BIT|VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT,
        VK_PIPELINE_STAGE_TRANSFER_BIT,VK_IMAGE_ASPECT_DEPTH_BIT);
    Barrier(fogDepth.color.image,VK_IMAGE_LAYOUT_UNDEFINED,VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
        0,VK_ACCESS_TRANSFER_WRITE_BIT,VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT,VK_PIPELINE_STAGE_TRANSFER_BIT,VK_IMAGE_ASPECT_DEPTH_BIT);
    VkImageCopy copy{};copy.srcSubresource={VK_IMAGE_ASPECT_DEPTH_BIT,0,0,1};copy.dstSubresource=copy.srcSubresource;
    copy.extent={options.width,options.height,1};
    vkCmdCopyImage(commands,depth.image,VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
        fogDepth.color.image,VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,1,&copy);
    Barrier(depth.image,VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL,
        VK_ACCESS_TRANSFER_READ_BIT,VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_READ_BIT|VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT|
            VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT,
        VK_PIPELINE_STAGE_TRANSFER_BIT,VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT|VK_PIPELINE_STAGE_LATE_FRAGMENT_TESTS_BIT|
            VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT,VK_IMAGE_ASPECT_DEPTH_BIT);
    Barrier(fogDepth.color.image,VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
        VK_ACCESS_TRANSFER_WRITE_BIT,VK_ACCESS_SHADER_READ_BIT,
        VK_PIPELINE_STAGE_TRANSFER_BIT,VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT,VK_IMAGE_ASPECT_DEPTH_BIT);

}

void EcstasyVulkanDevice::Storage::CreateFocusTargets()
{
    if(focusSource.descriptor)return;
    try {
        Require(color.view,"Focus source color has no retained view");
        for(auto* target:{&focusSource,&focusBlur}) {
            const bool half=target==&focusBlur;
            target->width=half ? std::max(1u,options.width/2):options.width;
            target->height=half ? std::max(1u,options.height/2):options.height;
            if(half) {
                CreateImage(target->color,target->width,target->height,VK_FORMAT_R8G8B8A8_UNORM,
                    VK_IMAGE_USAGE_TRANSFER_DST_BIT|VK_IMAGE_USAGE_TRANSFER_SRC_BIT|VK_IMAGE_USAGE_SAMPLED_BIT|
                    VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT,VK_IMAGE_ASPECT_COLOR_BIT);
                const VkImageView views[]={target->color.view};
                VkFramebufferCreateInfo create{};create.sType=VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO;
                create.renderPass=focusBlurRenderPass;create.attachmentCount=1;create.pAttachments=views;
                create.width=target->width;create.height=target->height;create.layers=1;
                vkRequired(vkCreateFramebuffer(device,&create,nullptr,&target->framebuffer),"vkCreateFramebuffer(focus half image)");
            }
            VkSamplerCreateInfo sampler{};sampler.sType=VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO;
            sampler.minFilter=sampler.magFilter=VK_FILTER_LINEAR;sampler.mipmapMode=VK_SAMPLER_MIPMAP_MODE_NEAREST;
            sampler.addressModeU=sampler.addressModeV=sampler.addressModeW=VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
            vkRequired(vkCreateSampler(device,&sampler,nullptr,&target->sampler),"vkCreateSampler(focus image)");
            const VkDescriptorPoolSize size{VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,3};
            VkDescriptorPoolCreateInfo pool{};pool.sType=VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
            pool.maxSets=1;pool.poolSizeCount=1;pool.pPoolSizes=&size;
            vkRequired(vkCreateDescriptorPool(device,&pool,nullptr,&target->descriptorPool),"vkCreateDescriptorPool(focus image)");
            VkDescriptorSetAllocateInfo allocation{};allocation.sType=VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
            allocation.descriptorPool=target->descriptorPool;allocation.descriptorSetCount=1;allocation.pSetLayouts=&descriptorLayout;
            vkRequired(vkAllocateDescriptorSets(device,&allocation,&target->descriptor),"vkAllocateDescriptorSets(focus image)");
            const VkDescriptorImageInfo image{target->sampler,half ? target->color.view:color.view,
                VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
            VkWriteDescriptorSet writes[3]{};
            for(std::uint32_t i=0;i<3;++i) {
                auto& write=writes[i];write.sType=VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
                write.dstSet=target->descriptor;write.dstBinding=i;write.descriptorCount=1;
                write.descriptorType=VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;write.pImageInfo=&image;
            }
            WriteDescriptors(3,writes);
        }
    }catch(...) {Destroy(focusBlur);Destroy(focusSource);throw;}
}

void EcstasyVulkanDevice::Storage::BlurFocus(const VkDrawBatch& batch)
{
    // The caller has ended the source pass, so color is its resolved,
    // transfer-readable image. The tap pass writes ONLY focusBlur, so its
    // unchanged source pixels can be sampled directly without a full-size
    // duplicate. The descriptor borrows color.view; no image owner aliases it.
    Barrier(color.image,VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
        VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT,VK_ACCESS_SHADER_READ_BIT,
        VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT,VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT);

    VkClearValue clear{};clear.color.float32[3]=1;
    VkRenderPassBeginInfo pass{};pass.sType=VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO;
    pass.renderPass=focusBlurRenderPass;pass.framebuffer=focusBlur.framebuffer;
    pass.renderArea={{0,0},{focusBlur.width,focusBlur.height}};pass.clearValueCount=1;pass.pClearValues=&clear;
    vkCmdBeginRenderPass(commands,&pass,VK_SUBPASS_CONTENTS_INLINE);
    VkDrawBatch tap;tap.target=-1;tap.blend=0x01020200u;tap.depth=tap.depthWrite=false;tap.textureFunction=7;
    tap.postProcess=true;
    tap.viewport={0,0,static_cast<float>(focusBlur.width),static_cast<float>(focusBlur.height),0,1};
    tap.scissor={{0,0},{focusBlur.width,focusBlur.height}};
    vkCmdBindPipeline(commands,VK_PIPELINE_BIND_POINT_GRAPHICS,Pipeline(tap));
    const VkDeviceSize vertexOffset=0;
    vkCmdBindVertexBuffers(commands,0,1,&vertices.buffer,&vertexOffset);
    vkCmdBindDescriptorSets(commands,VK_PIPELINE_BIND_POINT_GRAPHICS,pipelineLayout,1,1,&frameDescriptor,0,nullptr);
    vkCmdSetViewport(commands,0,1,&tap.viewport);
    vkCmdSetScissor(commands,0,1,&tap.scissor);
    const float blend[]={batch.focusBlend,batch.focusBlend,batch.focusBlend,batch.focusBlend};
    vkCmdSetBlendConstants(commands,blend);
    vkCmdBindDescriptorSets(commands,VK_PIPELINE_BIND_POINT_GRAPHICS,pipelineLayout,0,1,&focusSource.descriptor,0,nullptr);

    VkNativeDrawPush push{};
    push.function=7;push.test=0;push.scale=1.0f;push.minification=-1;
    vkCmdPushConstants(commands,pipelineLayout,VK_SHADER_STAGE_FRAGMENT_BIT|VK_SHADER_STAGE_VERTEX_BIT,
        0,sizeof(push),&push);
    // TRIANGLE_LIST preserves the same ordered three-vertex primitives.
    // Each triangle still blends/stores separately, retaining intermediate
    // RGBA8 quantization; no tap colors or filtering operations are combined.
    if(batch.focusPassCount>0)
        vkCmdDraw(commands,static_cast<std::uint32_t>(batch.focusPassCount)*3u,1,batch.focusFirst,0);
    vkCmdEndRenderPass(commands);
    Barrier(focusBlur.color.image,VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
        VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT,VK_ACCESS_SHADER_READ_BIT,
        VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT,VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT);
    Barrier(color.image,VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
        VK_ACCESS_SHADER_READ_BIT,VK_ACCESS_COLOR_ATTACHMENT_READ_BIT|VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT|VK_ACCESS_TRANSFER_READ_BIT,
        VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT,VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT|VK_PIPELINE_STAGE_TRANSFER_BIT);
}

void EcstasyVulkanDevice::Storage::CopyHistory(std::int32_t id,VkImage current,bool readableLayout)
{
    auto& target=renderedTargets.at(id);
    Require(target.previous.image,"History reader has no retained GPU image");
    if(readableLayout)Barrier(current,VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
        VK_ACCESS_SHADER_READ_BIT,VK_ACCESS_TRANSFER_READ_BIT,VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT,VK_PIPELINE_STAGE_TRANSFER_BIT);
    Barrier(target.previous.image,VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
        VK_ACCESS_SHADER_READ_BIT,VK_ACCESS_TRANSFER_WRITE_BIT,VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT,VK_PIPELINE_STAGE_TRANSFER_BIT);
    VkImageCopy copy{};copy.srcSubresource={VK_IMAGE_ASPECT_COLOR_BIT,0,0,1};copy.dstSubresource=copy.srcSubresource;
    copy.extent={target.width,target.height,1};
    vkCmdCopyImage(commands,current,VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,target.previous.image,VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,1,&copy);
    Barrier(target.previous.image,VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
        VK_ACCESS_TRANSFER_WRITE_BIT,VK_ACCESS_SHADER_READ_BIT,VK_PIPELINE_STAGE_TRANSFER_BIT,VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT);
    if(readableLayout)Barrier(current,VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
        VK_ACCESS_TRANSFER_READ_BIT,VK_ACCESS_SHADER_READ_BIT,VK_PIPELINE_STAGE_TRANSFER_BIT,VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT);
}

void EcstasyVulkanDevice::Storage::CreateFeedback(std::int32_t id,const VkDrawTexture* source)
{
    auto& target=renderedTargets.at(id);
    if(!target.feedback.image) {
        try {
            CreateImage(target.feedback,target.width,target.height,VK_FORMAT_R8G8B8A8_UNORM,
                VK_IMAGE_USAGE_TRANSFER_DST_BIT|VK_IMAGE_USAGE_SAMPLED_BIT,VK_IMAGE_ASPECT_COLOR_BIT);
            const VkDescriptorPoolSize size{VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,6};
            VkDescriptorPoolCreateInfo pool{};pool.sType=VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
            pool.maxSets=2;pool.poolSizeCount=1;pool.pPoolSizes=&size;
            vkRequired(vkCreateDescriptorPool(device,&pool,nullptr,&target.feedbackPool),"vkCreateDescriptorPool(current colour feedback)");
            const VkDescriptorSetLayout layouts[]={descriptorLayout,descriptorLayout};
            VkDescriptorSetAllocateInfo allocation{};allocation.sType=VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
            allocation.descriptorPool=target.feedbackPool;allocation.descriptorSetCount=2;allocation.pSetLayouts=layouts;
            VkDescriptorSet sets[2]{};
            vkRequired(vkAllocateDescriptorSets(device,&allocation,sets),"vkAllocateDescriptorSets(current colour feedback)");
            target.feedbackDescriptor=sets[0];target.filterFeedbackDescriptor=sets[1];
            const VkDescriptorImageInfo image{target.magnifiedSampler,target.feedback.view,VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
            VkWriteDescriptorSet writes[3]{};
            for(std::uint32_t index=0;index<3;++index) {
                auto& write=writes[index];write.sType=VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
                write.dstSet=target.feedbackDescriptor;write.dstBinding=index;write.descriptorCount=1;
                write.descriptorType=VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;write.pImageInfo=&image;
            }
            WriteDescriptors(3,writes);
        }catch(...) {
            if(target.feedbackPool)vkDestroyDescriptorPool(device,target.feedbackPool,nullptr);
            target.feedbackPool=VK_NULL_HANDLE;target.feedbackDescriptor=target.filterFeedbackDescriptor=VK_NULL_HANDLE;
            Destroy(target.feedback);throw;
        }
    }
    if(source) {
        Require(source->image.image && source->sampler && source->magnifiedSampler,
            "Destination filter lost its original FilterGrey upload");
        const VkDescriptorImageInfo images[]={
            {source->sampler,source->image.view,VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL},
            {source->magnifiedSampler,source->image.view,VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL},
            {target.magnifiedSampler,target.feedback.view,VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL}};
        VkWriteDescriptorSet writes[3]{};
        for(std::uint32_t index=0;index<3;++index) {
            auto& write=writes[index];write.sType=VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
            write.dstSet=target.filterFeedbackDescriptor;write.dstBinding=index;write.descriptorCount=1;
            write.descriptorType=VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;write.pImageInfo=images+index;
        }
        WriteDescriptors(3,writes);
    }
}

void EcstasyVulkanDevice::Storage::CopyFeedback(std::int32_t id)
{
    auto& target=renderedTargets.at(id);
    const auto current=id ? target.color.image:color.image;
    Require(current && target.feedback.image,"Current colour snapshot lost its independent image owner");
    // EndRenderPass resolves MSAA before this copy. LOAD resumes the same
    // multisampled scene/depth afterwards; history images never participate.
    Barrier(current,VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
        VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT,VK_ACCESS_TRANSFER_READ_BIT,
        VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT,VK_PIPELINE_STAGE_TRANSFER_BIT);
    Barrier(target.feedback.image,target.feedbackInitialized ? VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL:VK_IMAGE_LAYOUT_UNDEFINED,
        VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,target.feedbackInitialized ? VK_ACCESS_SHADER_READ_BIT:0,VK_ACCESS_TRANSFER_WRITE_BIT,
        target.feedbackInitialized ? VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT:VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT,VK_PIPELINE_STAGE_TRANSFER_BIT);
    VkImageCopy copy{};copy.srcSubresource={VK_IMAGE_ASPECT_COLOR_BIT,0,0,1};copy.dstSubresource=copy.srcSubresource;
    copy.extent={target.width,target.height,1};
    vkCmdCopyImage(commands,current,VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,target.feedback.image,VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,1,&copy);
    Barrier(target.feedback.image,VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
        VK_ACCESS_TRANSFER_WRITE_BIT,VK_ACCESS_SHADER_READ_BIT,VK_PIPELINE_STAGE_TRANSFER_BIT,VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT);
    target.feedbackInitialized=true;
}


void EcstasyVulkanDevice::Storage::DestroySmaa() noexcept
{
    for(auto pipeline:smaa.pipelines)if(pipeline)vkDestroyPipeline(device,pipeline,nullptr);
    for(auto layout:smaa.layouts)if(layout)vkDestroyPipelineLayout(device,layout,nullptr);
    if(smaa.pool)vkDestroyDescriptorPool(device,smaa.pool,nullptr);
    if(smaa.descriptorLayout)vkDestroyDescriptorSetLayout(device,smaa.descriptorLayout,nullptr);
    if(smaa.sampler)vkDestroySampler(device,smaa.sampler,nullptr);
    for(auto scratchFramebuffer:smaa.framebuffers)if(scratchFramebuffer)vkDestroyFramebuffer(device,scratchFramebuffer,nullptr);
    if(smaa.renderPass)vkDestroyRenderPass(device,smaa.renderPass,nullptr);
    for(auto& image:smaa.targets)Destroy(image);
    for(auto& image:smaa.tables)Destroy(image);
    Destroy(smaa.lookupUpload);
    smaa={};
}

void EcstasyVulkanDevice::Storage::CreateSmaa()
{
    if(smaa.renderPass)return;
    try {
        for(auto& image:smaa.targets)
            CreateImage(image,options.width,options.height,VK_FORMAT_R8G8B8A8_UNORM,
                VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT|VK_IMAGE_USAGE_SAMPLED_BIT,VK_IMAGE_ASPECT_COLOR_BIT);
        constexpr auto lookupUsage=VK_IMAGE_USAGE_TRANSFER_DST_BIT|VK_IMAGE_USAGE_SAMPLED_BIT;
        CreateImage(smaa.tables[0],AREATEX_WIDTH,AREATEX_HEIGHT,VK_FORMAT_R8G8_UNORM,lookupUsage,VK_IMAGE_ASPECT_COLOR_BIT);
        CreateImage(smaa.tables[1],SEARCHTEX_WIDTH,SEARCHTEX_HEIGHT,VK_FORMAT_R8_UNORM,lookupUsage,VK_IMAGE_ASPECT_COLOR_BIT);
        static_assert(sizeof(areaTexBytes)==AREATEX_SIZE && sizeof(searchTexBytes)==SEARCHTEX_SIZE,"SMAA lookup sizes");
        CreateBuffer(smaa.lookupUpload,AREATEX_SIZE+SEARCHTEX_SIZE,VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
            VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT|VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,true);
        auto* output=static_cast<std::uint8_t*>(smaa.lookupUpload.mapped);
        std::memcpy(output,areaTexBytes,AREATEX_SIZE);
        std::memcpy(output+AREATEX_SIZE,searchTexBytes,SEARCHTEX_SIZE);

        VkAttachmentDescription attachment{};
        attachment.format=VK_FORMAT_R8G8B8A8_UNORM;attachment.samples=VK_SAMPLE_COUNT_1_BIT;
        attachment.loadOp=VK_ATTACHMENT_LOAD_OP_CLEAR;attachment.storeOp=VK_ATTACHMENT_STORE_OP_STORE;
        attachment.stencilLoadOp=VK_ATTACHMENT_LOAD_OP_DONT_CARE;
        attachment.stencilStoreOp=VK_ATTACHMENT_STORE_OP_DONT_CARE;
        attachment.initialLayout=VK_IMAGE_LAYOUT_UNDEFINED;
        attachment.finalLayout=VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
        const VkAttachmentReference target{0,VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL};
        VkSubpassDescription subpass{};subpass.pipelineBindPoint=VK_PIPELINE_BIND_POINT_GRAPHICS;
        subpass.colorAttachmentCount=1;subpass.pColorAttachments=&target;
        const VkSubpassDependency dependencies[]={
            {VK_SUBPASS_EXTERNAL,0,VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT,VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT,
                VK_ACCESS_SHADER_READ_BIT,VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT,VK_DEPENDENCY_BY_REGION_BIT},
            {0,VK_SUBPASS_EXTERNAL,VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT,VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT,
                VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT,VK_ACCESS_SHADER_READ_BIT,VK_DEPENDENCY_BY_REGION_BIT}};
        VkRenderPassCreateInfo pass{};pass.sType=VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO;
        pass.attachmentCount=1;pass.pAttachments=&attachment;pass.subpassCount=1;pass.pSubpasses=&subpass;
        pass.dependencyCount=2;pass.pDependencies=dependencies;
        vkRequired(vkCreateRenderPass(device,&pass,nullptr,&smaa.renderPass),"vkCreateRenderPass(SMAA)");
        VkFramebufferCreateInfo scratchFramebuffer{};scratchFramebuffer.sType=VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO;
        scratchFramebuffer.renderPass=smaa.renderPass;scratchFramebuffer.attachmentCount=1;
        scratchFramebuffer.width=options.width;scratchFramebuffer.height=options.height;scratchFramebuffer.layers=1;
        for(std::size_t i=0;i<smaa.targets.size();++i) {
            scratchFramebuffer.pAttachments=&smaa.targets[i].view;
            vkRequired(vkCreateFramebuffer(device,&scratchFramebuffer,nullptr,&smaa.framebuffers[i]),"vkCreateFramebuffer(SMAA)");
        }

        VkSamplerCreateInfo sampler{};sampler.sType=VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO;
        sampler.magFilter=sampler.minFilter=VK_FILTER_LINEAR;
        sampler.addressModeU=sampler.addressModeV=sampler.addressModeW=VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
        vkRequired(vkCreateSampler(device,&sampler,nullptr,&smaa.sampler),"vkCreateSampler(SMAA)");
        const VkDescriptorSetLayoutBinding binding{0,VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,1,VK_SHADER_STAGE_FRAGMENT_BIT,nullptr};
        VkDescriptorSetLayoutCreateInfo descriptor{};descriptor.sType=VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
        descriptor.bindingCount=1;descriptor.pBindings=&binding;
        vkRequired(vkCreateDescriptorSetLayout(device,&descriptor,nullptr,&smaa.descriptorLayout),"vkCreateDescriptorSetLayout(SMAA)");
        const VkDescriptorPoolSize size{VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,5};
        VkDescriptorPoolCreateInfo pool{};pool.sType=VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
        pool.maxSets=5;pool.poolSizeCount=1;pool.pPoolSizes=&size;
        vkRequired(vkCreateDescriptorPool(device,&pool,nullptr,&smaa.pool),"vkCreateDescriptorPool(SMAA)");
        std::array<VkDescriptorSetLayout,5> layouts{};
        layouts.fill(smaa.descriptorLayout);
        VkDescriptorSetAllocateInfo allocation{};allocation.sType=VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
        allocation.descriptorPool=smaa.pool;allocation.descriptorSetCount=5;allocation.pSetLayouts=layouts.data();
        vkRequired(vkAllocateDescriptorSets(device,&allocation,smaa.descriptors.data()),"vkAllocateDescriptorSets(SMAA)");
        const VkImageView views[]{renderedTargets.at(0).feedback.view,smaa.targets[0].view,smaa.targets[1].view,
            smaa.tables[0].view,smaa.tables[1].view};
        for(std::size_t i=0;i<smaa.descriptors.size();++i) {
            const VkDescriptorImageInfo image{smaa.sampler,views[i],VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
            VkWriteDescriptorSet write{};write.sType=VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
            write.dstSet=smaa.descriptors[i];write.descriptorCount=1;
            write.descriptorType=VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;write.pImageInfo=&image;
            vkUpdateDescriptorSets(device,1,&write,0,nullptr);
        }

        struct Program {
            const std::uint32_t* vertex;
            std::size_t vertexSize;
            const std::uint32_t* fragment;
            std::size_t fragmentSize;
            std::uint32_t descriptors;
        };
        constexpr Program programs[]{
            {smaaEdgeVert,sizeof(smaaEdgeVert),smaaEdgeFrag,sizeof(smaaEdgeFrag),1},
            {smaaWeightVert,sizeof(smaaWeightVert),smaaWeightFrag,sizeof(smaaWeightFrag),3},
            {smaaBlendVert,sizeof(smaaBlendVert),smaaBlendFrag,sizeof(smaaBlendFrag),2}};
        const VkPushConstantRange push{VK_SHADER_STAGE_VERTEX_BIT|VK_SHADER_STAGE_FRAGMENT_BIT,0,32};
        VkPipelineVertexInputStateCreateInfo vertexInput{};vertexInput.sType=VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO;
        VkPipelineInputAssemblyStateCreateInfo topology{};topology.sType=VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO;
        topology.topology=VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
        VkPipelineViewportStateCreateInfo viewport{};viewport.sType=VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO;
        viewport.viewportCount=1;viewport.scissorCount=1;
        VkPipelineRasterizationStateCreateInfo raster{};raster.sType=VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO;raster.lineWidth=1.0f;
        VkPipelineMultisampleStateCreateInfo sample{};sample.sType=VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO;
        sample.rasterizationSamples=VK_SAMPLE_COUNT_1_BIT;
        VkPipelineColorBlendAttachmentState colorWrite{};
        colorWrite.colorWriteMask=VK_COLOR_COMPONENT_R_BIT|VK_COLOR_COMPONENT_G_BIT|VK_COLOR_COMPONENT_B_BIT|VK_COLOR_COMPONENT_A_BIT;
        VkPipelineColorBlendStateCreateInfo blend{};blend.sType=VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO;
        blend.attachmentCount=1;blend.pAttachments=&colorWrite;
        constexpr VkDynamicState dynamicStates[]{VK_DYNAMIC_STATE_VIEWPORT,VK_DYNAMIC_STATE_SCISSOR};
        VkPipelineDynamicStateCreateInfo dynamic{};dynamic.sType=VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO;
        dynamic.dynamicStateCount=2;dynamic.pDynamicStates=dynamicStates;
        for(std::size_t i=0;i<smaa.pipelines.size();++i) {
            VkPipelineLayoutCreateInfo layout{};layout.sType=VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
            layout.setLayoutCount=programs[i].descriptors;layout.pSetLayouts=layouts.data();
            layout.pushConstantRangeCount=1;layout.pPushConstantRanges=&push;
            vkRequired(vkCreatePipelineLayout(device,&layout,nullptr,&smaa.layouts[i]),"vkCreatePipelineLayout(SMAA)");
            std::array<VkPipelineShaderStageCreateInfo,2> stages{};
            try {
                for(std::size_t stage=0;stage<stages.size();++stage) {
                    VkShaderModuleCreateInfo module{};module.sType=VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO;
                    module.pCode=stage?programs[i].fragment:programs[i].vertex;
                    module.codeSize=stage?programs[i].fragmentSize:programs[i].vertexSize;
                    stages[stage].sType=VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
                    stages[stage].stage=stage?VK_SHADER_STAGE_FRAGMENT_BIT:VK_SHADER_STAGE_VERTEX_BIT;
                    stages[stage].pName="main";
                    vkRequired(vkCreateShaderModule(device,&module,nullptr,&stages[stage].module),"vkCreateShaderModule(SMAA)");
                }
                VkGraphicsPipelineCreateInfo pipeline{};pipeline.sType=VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO;
                pipeline.stageCount=2;pipeline.pStages=stages.data();pipeline.pVertexInputState=&vertexInput;
                pipeline.pInputAssemblyState=&topology;pipeline.pViewportState=&viewport;pipeline.pRasterizationState=&raster;
                pipeline.pMultisampleState=&sample;pipeline.pColorBlendState=&blend;pipeline.pDynamicState=&dynamic;
                pipeline.layout=smaa.layouts[i];pipeline.renderPass=i==2?postProcessRenderPass:smaa.renderPass;
                vkRequired(vkCreateGraphicsPipelines(device,VK_NULL_HANDLE,1,&pipeline,nullptr,&smaa.pipelines[i]),
                    "vkCreateGraphicsPipelines(SMAA)");
            } catch(...) {
                for(const auto& stage:stages)if(stage.module)vkDestroyShaderModule(device,stage.module,nullptr);
                throw;
            }
            for(const auto& stage:stages)vkDestroyShaderModule(device,stage.module,nullptr);
        }
    } catch(...) {DestroySmaa();throw;}
}

void EcstasyVulkanDevice::Storage::RenderSmaa()
{
    if(!smaa.tablesReady) {
        constexpr std::array<VkExtent3D,2> extents{{{AREATEX_WIDTH,AREATEX_HEIGHT,1},{SEARCHTEX_WIDTH,SEARCHTEX_HEIGHT,1}}};
        for(std::size_t i=0;i<smaa.tables.size();++i) {
            auto image=smaa.tables[i].image;
            Barrier(image,VK_IMAGE_LAYOUT_UNDEFINED,VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,0,VK_ACCESS_TRANSFER_WRITE_BIT,
                VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT,VK_PIPELINE_STAGE_TRANSFER_BIT);
            VkBufferImageCopy copy{};copy.bufferOffset=i?AREATEX_SIZE:0;
            copy.imageSubresource={VK_IMAGE_ASPECT_COLOR_BIT,0,0,1};copy.imageExtent=extents[i];
            vkCmdCopyBufferToImage(commands,smaa.lookupUpload.buffer,image,VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,1,&copy);
            Barrier(image,VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                VK_ACCESS_TRANSFER_WRITE_BIT,VK_ACCESS_SHADER_READ_BIT,VK_PIPELINE_STAGE_TRANSFER_BIT,VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT);
        }
        smaa.tablesReady=true;
    }
    CopyFeedback(0);
    const VkRect2D area{{0,0},{options.width,options.height}};
    const VkViewport viewport{0,0,static_cast<float>(options.width),static_cast<float>(options.height),0,1};
    const bool ultra=options.antialiasing==EcstasyAntialiasing::SmaaUltra;
    const struct {float metrics[4];float threshold;std::int32_t search,diagonal,corner;} push{
        {1.0f/viewport.width,1.0f/viewport.height,viewport.width,viewport.height},
        ultra?0.05f:0.1f,ultra?32:16,ultra?16:8,25};
    static_assert(sizeof(push)==32,"SMAA shader constants");
    const VkDescriptorSet descriptors[3][3]={{smaa.descriptors[0]},
        {smaa.descriptors[1],smaa.descriptors[3],smaa.descriptors[4]},
        {smaa.descriptors[0],smaa.descriptors[2]}};
    constexpr std::uint32_t counts[]{1,3,2};
    const VkClearValue clear{};
    for(std::size_t i=0;i<smaa.pipelines.size();++i) {
        VkRenderPassBeginInfo pass{};pass.sType=VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO;
        pass.renderPass=i==2?postProcessRenderPass:smaa.renderPass;
        pass.framebuffer=i==2?postProcessFramebuffer:smaa.framebuffers[i];pass.renderArea=area;
        pass.clearValueCount=i==2?0:1;pass.pClearValues=i==2?nullptr:&clear;
        vkCmdBeginRenderPass(commands,&pass,VK_SUBPASS_CONTENTS_INLINE);
        vkCmdBindPipeline(commands,VK_PIPELINE_BIND_POINT_GRAPHICS,smaa.pipelines[i]);
        vkCmdSetViewport(commands,0,1,&viewport);vkCmdSetScissor(commands,0,1,&area);
        vkCmdBindDescriptorSets(commands,VK_PIPELINE_BIND_POINT_GRAPHICS,smaa.layouts[i],0,counts[i],descriptors[i],0,nullptr);
        vkCmdPushConstants(commands,smaa.layouts[i],VK_SHADER_STAGE_VERTEX_BIT|VK_SHADER_STAGE_FRAGMENT_BIT,0,sizeof(push),&push);
        vkCmdDraw(commands,3,1,0,0);
        vkCmdEndRenderPass(commands);
    }
}

EcstasyVulkanDevice::Storage::PipelineState EcstasyVulkanDevice::Storage::DescribePipeline(
    const VkDrawBatch& batch,bool samplingDepth) const
{
    Require(!samplingDepth || (!batch.target && !batch.depth && !batch.depthWrite && !batch.postProcess),
        "Depth sampling pass cannot attach or modify its sampled source depth");
    const bool multisampled=batch.target==0 && !batch.postProcess && samples!=VK_SAMPLE_COUNT_1_BIT;
    // Source state is already constant over a batch. Keep only the actual
    // material filter enum in the pipeline key: fog uses minification as a
    // per-frame palette-table offset, and the other image passes ignore it.
    const std::int32_t materialMinification=batch.textureFunction<4 || batch.textureFunction==10 || batch.textureFunction==12 || batch.textureFunction==13 || batch.textureFunction==14 || batch.textureFunction==15 ? batch.minification:0;
    const bool indexedTextures=batch.texturePage!=VkDrawBatch::NoTexturePage;
    PipelineState state;
    state.multisampled=multisampled;state.indexedTextures=indexedTextures;state.materialMinification=materialMinification;
    state.generated=batch.gpuGenerated;
    std::uint32_t blendBits{};
    if(state.generated)std::memcpy(&blendBits,&batch.blendConstant,sizeof(blendBits));
    state.key=std::make_tuple(batch.blend|(batch.pcGlassMask?0x80000000u:0u),batch.depth,batch.depthWrite,batch.postProcess,multisampled,samplingDepth,
        batch.textureFunction,batch.alphaTest,materialMinification,batch.wireframe,batch.untextured,batch.clampTopLeft,
        batch.showcaseEnvironmentBlend,batch.screenLinearColor,indexedTextures,batch.particleQuads,state.generated,blendBits,
        state.generated?batch.generatedRaster:std::uint16_t(0),batch.sourceDepthDirect);
    return state;
}
VkPipeline EcstasyVulkanDevice::Storage::CachedPipeline(const PipelineKey& key)
{
    // Adjacent draws often differ only in geometry or texture, neither
    // of which changes pipeline state.
    if(lastPipeline && lastPipelineKey==key)return lastPipeline;
    const auto found=pipelines.find(key);
    if(found!=pipelines.end()) {
        lastPipelineKey=key;lastPipeline=found->second;
        return lastPipeline;
    }
    return VK_NULL_HANDLE;
}
VkPipeline EcstasyVulkanDevice::Storage::Pipeline(const VkDrawBatch& batch,bool samplingDepth)
{
    const auto state=DescribePipeline(batch,samplingDepth);
    if(const auto found=CachedPipeline(state.key))return found;
    const auto started=std::chrono::steady_clock::now();
    const auto result=CreatePipeline(batch,samplingDepth,state);
    try {pipelines.emplace(state.key,result);}catch(...) {vkDestroyPipeline(device,result,nullptr);throw;}
    ++statistics.pipelineCreations;
    statistics.pipelineBuildMilliseconds+=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-started).count();
    statistics.pipelineCompilerThreads=std::max(1u,statistics.pipelineCompilerThreads);
    lastPipelineKey=state.key;lastPipeline=result;return result;
}
void EcstasyVulkanDevice::Storage::PrepareTrackDescriptors(std::vector<VkDrawBatch>& batches)
{
    if(trackDescriptorGeneration!=batchTextureGeneration) {
        vkRequired(vkResetDescriptorPool(device,trackDescriptorPool,0),"vkResetDescriptorPool(PC track)");
        recordingGeneration.fetch_add(1,std::memory_order_relaxed);
        trackDescriptors.clear();trackDescriptorGeneration=batchTextureGeneration;
    }
    for(auto& batch:batches)if(batch.pcTrack) {
        std::array<std::uint64_t,8> key{};std::array<VkDescriptorImageInfo,4> images{};
        for(std::size_t stage=0;stage<4;++stage) {
            const auto& source=batch.pcTrack->samplers[stage];std::uint32_t bias{};std::memcpy(&bias,&source.lodBias,4);
            const std::array<std::uint32_t,8> state{{source.addressU,source.addressV,source.minFilter,source.magFilter,
                source.mipFilter,bias,source.anisotropy,source.border}};
            auto sampler=trackSamplers.find(state);
            if(sampler==trackSamplers.end()) {
                VkSamplerCreateInfo create{};create.sType=VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO;
                create.minFilter=create.magFilter=VK_FILTER_LINEAR;create.mipmapMode=VK_SAMPLER_MIPMAP_MODE_LINEAR;
                create.addressModeU=source.addressU==1?VK_SAMPLER_ADDRESS_MODE_REPEAT:VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
                create.addressModeV=source.addressV==1?VK_SAMPLER_ADDRESS_MODE_REPEAT:VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
                create.addressModeW=VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;create.mipLodBias=source.lodBias;
                create.minLod=0;create.maxLod=VK_LOD_CLAMP_NONE;create.maxAnisotropy=1;
                VkSampler value{};vkRequired(vkCreateSampler(device,&create,nullptr,&value),"vkCreateSampler(PC track source)");
                sampler=trackSamplers.emplace(state,value).first;
            }
            const auto& image=textures.at(batch.trackTextures[stage]);
            images[stage]={sampler->second,image.image.view,VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
            std::memcpy(&key[stage*2],&images[stage].imageView,sizeof(images[stage].imageView));
            std::memcpy(&key[stage*2+1],&images[stage].sampler,sizeof(images[stage].sampler));
        }
        auto found=trackDescriptors.find(key);
        if(found==trackDescriptors.end()) {
            VkDescriptorSet descriptor{};VkDescriptorSetAllocateInfo allocation{};allocation.sType=VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
            allocation.descriptorPool=trackDescriptorPool;allocation.descriptorSetCount=1;allocation.pSetLayouts=&trackDescriptorLayout;
            vkRequired(vkAllocateDescriptorSets(device,&allocation,&descriptor),"vkAllocateDescriptorSets(PC track)");
            VkWriteDescriptorSet writes[4]{};
            for(std::uint32_t stage=0;stage<4;++stage) {
                writes[stage].sType=VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;writes[stage].dstSet=descriptor;writes[stage].dstBinding=stage;
                writes[stage].descriptorCount=1;writes[stage].descriptorType=VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;writes[stage].pImageInfo=&images[stage];
            }
            WriteDescriptors(4,writes);found=trackDescriptors.emplace(key,descriptor).first;
        }
        batch.trackDescriptor=found->second;
    }
}
VkPipeline EcstasyVulkanDevice::Storage::CreatePipeline(const VkDrawBatch& batch,bool samplingDepth,
    const PipelineState& state) const
{
    const auto multisampled=state.multisampled;
    const auto indexedTextures=state.indexedTextures;
    const auto materialMinification=state.materialMinification;
    VkPipelineShaderStageCreateInfo stages[2]{};
    stages[0].sType=VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;stages[0].stage=VK_SHADER_STAGE_VERTEX_BIT;
    stages[0].module=batch.pcTrack?trackVertexShader:batch.particleQuads ? particleVertexShader:indexedTextures ? batchVertexShader:vertexShader;
    stages[0].pName="main";
    stages[1].sType=VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;stages[1].stage=VK_SHADER_STAGE_FRAGMENT_BIT;
    stages[1].module=batch.pcTrack?trackFragmentShader:indexedTextures ? batchFragmentShader:
        batch.screenLinearColor ? screenLinearFragmentShader:fragmentShader;
    stages[1].pName="main";
    const std::array<std::int32_t,6> materialState{{batch.textureFunction,batch.alphaTest,materialMinification,
        batch.untextured ? 0:1,batch.clampTopLeft ? 1:0,batch.showcaseEnvironmentBlend ? 1:0}};
    const VkSpecializationMapEntry materialEntries[]={{0,0,sizeof(std::int32_t)},
        {1,sizeof(std::int32_t),sizeof(std::int32_t)},{2,sizeof(std::int32_t)*2,sizeof(std::int32_t)},
        {3,sizeof(std::int32_t)*3,sizeof(std::int32_t)},{4,sizeof(std::int32_t)*4,sizeof(std::int32_t)},
        {5,sizeof(std::int32_t)*5,sizeof(std::int32_t)}};
    const VkSpecializationInfo materialSpecialization{6,materialEntries,sizeof(materialState),materialState.data()};
    stages[1].pSpecializationInfo=&materialSpecialization;
    VkVertexInputBindingDescription vertexBindings[]={{0,sizeof(VkVertex),VK_VERTEX_INPUT_RATE_VERTEX},{1,sizeof(VkTrackUv),VK_VERTEX_INPUT_RATE_VERTEX}};
    VkVertexInputAttributeDescription attributes[]={{0,0,VK_FORMAT_R32G32B32A32_SFLOAT,offsetof(VkVertex,position)},
        {1,0,VK_FORMAT_R32G32B32_SFLOAT,offsetof(VkVertex,uvq)},
        {2,0,VK_FORMAT_R32G32B32A32_SFLOAT,offsetof(VkVertex,color)},
        {3,0,VK_FORMAT_R32G32_SFLOAT,offsetof(VkVertex,lod)},
        {4,0,VK_FORMAT_R32_UINT,offsetof(VkVertex,glyphBoundsIndex)},
        {5,0,VK_FORMAT_R32G32B32_SFLOAT,offsetof(VkVertex,normal)},
        {6,1,VK_FORMAT_R32G32_SFLOAT,0},{7,1,VK_FORMAT_R32G32_SFLOAT,8},{8,1,VK_FORMAT_R32G32_SFLOAT,16}};
    VkPipelineVertexInputStateCreateInfo vertexInput{};vertexInput.sType=VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO;
    if(!batch.particleQuads) {
        vertexInput.vertexBindingDescriptionCount=batch.pcTrack?2u:1u;vertexInput.pVertexBindingDescriptions=vertexBindings;
        vertexInput.vertexAttributeDescriptionCount=batch.pcTrack?9u:6u;vertexInput.pVertexAttributeDescriptions=attributes;
    }
    VkPipelineInputAssemblyStateCreateInfo assembly{};assembly.sType=VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO;
    assembly.topology=batch.particleQuads ? VK_PRIMITIVE_TOPOLOGY_TRIANGLE_STRIP:
        batch.wireframe ? VK_PRIMITIVE_TOPOLOGY_LINE_LIST:VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
    VkPipelineViewportStateCreateInfo viewport{};viewport.sType=VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO;
    viewport.viewportCount=1;viewport.scissorCount=1;
    if(state.generated) {viewport.pViewports=&batch.viewport;viewport.pScissors=&batch.scissor;}
    VkPipelineRasterizationStateCreateInfo raster{};raster.sType=VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO;
    raster.polygonMode=VK_POLYGON_MODE_FILL;
    raster.cullMode=VK_CULL_MODE_NONE;raster.frontFace=VK_FRONT_FACE_COUNTER_CLOCKWISE;raster.lineWidth=1;
    VkPipelineMultisampleStateCreateInfo multisample{};multisample.sType=VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO;
    multisample.rasterizationSamples=multisampled ? samples:VK_SAMPLE_COUNT_1_BIT;
    VkPipelineDepthStencilStateCreateInfo depthState{};depthState.sType=VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO;
    depthState.depthTestEnable=batch.depth ? VK_TRUE:VK_FALSE;depthState.depthWriteEnable=batch.depthWrite ? VK_TRUE:VK_FALSE;
    depthState.depthCompareOp=VK_COMPARE_OP_LESS_OR_EQUAL;
    if(batch.pcTrack) {
        const VkCompareOp comparisons[]={VK_COMPARE_OP_ALWAYS,VK_COMPARE_OP_NEVER,VK_COMPARE_OP_LESS,VK_COMPARE_OP_EQUAL,
            VK_COMPARE_OP_LESS_OR_EQUAL,VK_COMPARE_OP_GREATER,VK_COMPARE_OP_NOT_EQUAL,VK_COMPARE_OP_GREATER_OR_EQUAL,VK_COMPARE_OP_ALWAYS};
        depthState.depthCompareOp=comparisons[(batch.alphaTest>>16)&15];
        if(batch.pcTrack->cullEnable)raster.cullMode=batch.pcTrack->cullMode?VK_CULL_MODE_FRONT_BIT:VK_CULL_MODE_BACK_BIT;
    }
    if(batch.sourceDepthDirect)switch(depthState.depthCompareOp) {
        case VK_COMPARE_OP_LESS:depthState.depthCompareOp=VK_COMPARE_OP_GREATER;break;
        case VK_COMPARE_OP_LESS_OR_EQUAL:depthState.depthCompareOp=VK_COMPARE_OP_GREATER_OR_EQUAL;break;
        case VK_COMPARE_OP_GREATER:depthState.depthCompareOp=VK_COMPARE_OP_LESS;break;
        case VK_COMPARE_OP_GREATER_OR_EQUAL:depthState.depthCompareOp=VK_COMPARE_OP_LESS_OR_EQUAL;break;
        default:break;
    }

    VkPipelineColorBlendAttachmentState blend{};blend.colorWriteMask=VK_COLOR_COMPONENT_R_BIT|VK_COLOR_COMPONENT_G_BIT|VK_COLOR_COMPONENT_B_BIT|VK_COLOR_COMPONENT_A_BIT;
    if(batch.pcGlassMask)blend.colorWriteMask=VK_COLOR_COMPONENT_A_BIT;
    // Exact algebraic reduction of the source ALPHA equation (A-B)*C+D.
    // Reject an unsupported equation rather than silently replacing it with
    // conventional transparency. All original Flailer equations are retained.
    const int a=static_cast<int>(batch.blend&255u),b=static_cast<int>((batch.blend>>8)&255u),
        c=static_cast<int>((batch.blend>>16)&255u),d=static_cast<int>(batch.blend>>24);
    Require(a<=2 && b<=2 && c<=2 && d<=2,"Source ALPHA selector is outside its defined domain");
    const VkBlendFactor factor=c==0 ? VK_BLEND_FACTOR_SRC_ALPHA : c==1 ? VK_BLEND_FACTOR_DST_ALPHA : VK_BLEND_FACTOR_CONSTANT_ALPHA;
    const VkBlendFactor inverse=c==0 ? VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA : c==1 ? VK_BLEND_FACTOR_ONE_MINUS_DST_ALPHA : VK_BLEND_FACTOR_ONE_MINUS_CONSTANT_ALPHA;
    auto coefficient=[&](int lane,bool& negative) {
        const int variable=(a==lane ? 1:0)-(b==lane ? 1:0),constant=d==lane ? 1:0;
        negative=variable<0 && constant==0;
        if(!variable)return constant ? VK_BLEND_FACTOR_ONE:VK_BLEND_FACTOR_ZERO;
        if(variable==1 && !constant)return factor;
        if(variable==-1)return constant ? inverse:factor;
        throw std::runtime_error("Source ALPHA equation requires a destination-feedback render path");
    };
    bool sourceNegative{},destinationNegative{};
    blend.srcColorBlendFactor=coefficient(0,sourceNegative);blend.dstColorBlendFactor=coefficient(1,destinationNegative);
    Require(!(sourceNegative && destinationNegative),"Source ALPHA equation has two negative terms");
    blend.colorBlendOp=sourceNegative ? VK_BLEND_OP_REVERSE_SUBTRACT : destinationNegative ? VK_BLEND_OP_SUBTRACT:VK_BLEND_OP_ADD;
    // An exact source overwrite has no destination term. Avoid enabling
    // the native read/modify/write blend stage for that same equation;
    // destination-alpha and all other source ALPHA equations still blend.
    blend.blendEnable=blend.srcColorBlendFactor==VK_BLEND_FACTOR_ONE &&
        blend.dstColorBlendFactor==VK_BLEND_FACTOR_ZERO && blend.colorBlendOp==VK_BLEND_OP_ADD ? VK_FALSE:VK_TRUE;
    // The GS stores the fragment alpha independently of its RGB ALPHA blend.
    // GS ALPHA_2=0x48: (Cs - 0)*As + Cd. Vulkan SRC_ALPHA saturates
    // As to [0,1], while retail GS can use 0..255/128. The frontend
    // fragment shader folds its quantized Cs*As into RGB, so the fixed
    // Vulkan attachment only sums ONE+ONE. This is not a GS emulator.
    if(batch.showcaseEnvironmentBlend) {
        Require(batch.blend==0x01000200u && batch.textureFunction==0 &&
            !batch.untextured && batch.alphaTest==0 && !batch.postProcess,
            "Frontend environment material lost PAL additive source-alpha state");
        blend.srcColorBlendFactor=VK_BLEND_FACTOR_ONE;
        blend.dstColorBlendFactor=VK_BLEND_FACTOR_ONE;
        blend.colorBlendOp=VK_BLEND_OP_ADD;
        blend.blendEnable=VK_TRUE;
    }
    blend.srcAlphaBlendFactor=VK_BLEND_FACTOR_ONE;blend.dstAlphaBlendFactor=VK_BLEND_FACTOR_ZERO;blend.alphaBlendOp=VK_BLEND_OP_ADD;
    if(batch.pcTrack) {
        blend.srcAlphaBlendFactor=blend.srcColorBlendFactor;blend.dstAlphaBlendFactor=blend.dstColorBlendFactor;
        blend.alphaBlendOp=blend.colorBlendOp;
    }
    VkPipelineColorBlendStateCreateInfo blending{};blending.sType=VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO;
    blending.attachmentCount=1;blending.pAttachments=&blend;
    std::fill(std::begin(blending.blendConstants),std::end(blending.blendConstants),batch.blendConstant);
    const VkDynamicState dynamicStates[]={VK_DYNAMIC_STATE_VIEWPORT,VK_DYNAMIC_STATE_SCISSOR,VK_DYNAMIC_STATE_BLEND_CONSTANTS};
    VkPipelineDynamicStateCreateInfo dynamic{};dynamic.sType=VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO;
    dynamic.dynamicStateCount=state.generated?0u:3u;dynamic.pDynamicStates=dynamicStates;
    VkGraphicsPipelineCreateInfo pipeline{};pipeline.sType=VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO;
    VkPipelineCreateFlags2CreateInfoKHR generatedFlags{};generatedFlags.sType=VK_STRUCTURE_TYPE_PIPELINE_CREATE_FLAGS_2_CREATE_INFO_KHR;
    if(state.generated) {generatedFlags.flags=VK_PIPELINE_CREATE_2_INDIRECT_BINDABLE_BIT_EXT;pipeline.pNext=&generatedFlags;}
    pipeline.stageCount=2;pipeline.pStages=stages;pipeline.pVertexInputState=&vertexInput;pipeline.pInputAssemblyState=&assembly;
    pipeline.pViewportState=&viewport;pipeline.pRasterizationState=&raster;pipeline.pMultisampleState=&multisample;
    pipeline.pDepthStencilState=&depthState;pipeline.pColorBlendState=&blending;pipeline.pDynamicState=&dynamic;
    pipeline.layout=batch.pcTrack?trackPipelineLayout:pipelineLayout;pipeline.renderPass=samplingDepth ? depthSamplingRenderPass:batch.postProcess ? postProcessRenderPass:
        multisampled ? multisampleRenderPass:renderPass;pipeline.subpass=0;
    VkPipeline result{};
    const auto status=vkCreateGraphicsPipelines(device,pipelineCache,1,&pipeline,nullptr,&result);
    if(status!=VK_SUCCESS) {
        if(result)vkDestroyPipeline(device,result,nullptr);
        vkRequired(status,"vkCreateGraphicsPipelines");
    }
    return result;
}

void EcstasyVulkanDevice::Storage::RecordDepthTransfers(const std::vector<EcstasyDepthTransfer>& requests,
    const std::array<double,2>& displayTranslation)
{
    // Copy this scene's requested samples after its depth writes. Publish
    // them only at the next completed-frame boundary, as before; CPU scene
    // construction has already consumed the preceding sample generation.
    if(requests.empty())return;
    Require(requests.size()<=MaximumDepthReadbacks && depthReadbacks.empty(),
        "Native depth requests exceed their source target bound or were not retired");
    Require(depth.image!=VK_NULL_HANDLE,"Source depth request has no native attachment");
    const auto pixels=static_cast<VkDeviceSize>(options.width)*options.height;
    Require(pixels<=std::numeric_limits<VkDeviceSize>::max()/(MaximumDepthReadbacks*sizeof(float)),
        "Native depth attachment/request byte bound overflow");
    const auto maximum=pixels*MaximumDepthReadbacks*sizeof(float);
    VkDeviceSize totalBytes=0;
    depthReadbacks.reserve(MaximumDepthReadbacks);
    const auto sx=static_cast<float>(options.width)/static_cast<float>(options.logicalWidth);
    const auto sy=static_cast<float>(options.height)/static_cast<float>(options.logicalHeight);
    for(const auto& request:requests) {
        DepthReadback copy;copy.request=request;copy.scaleX=sx;copy.scaleY=sy;
        // Calibration moves the PC colour/depth viewport. Read the same
        // translated pixels; the original DISPLAY offset did not move VRAM.
        // Retain the translation until this submission's fence completes.
        copy.translationX=displayTranslation[0]*options.width;
        copy.translationY=displayTranslation[1]*options.height;
        const auto clipCoordinate=[](double coordinate,std::uint32_t extent) {
            return static_cast<std::int32_t>(std::clamp(coordinate,0.0,static_cast<double>(extent)));
        };
        copy.left=clipCoordinate(std::floor(copy.SampleX(0)),options.width);
        copy.top=clipCoordinate(std::floor(copy.SampleY(0)),options.height);
        const auto right=clipCoordinate(std::floor(copy.SampleX(request.width-1))+1.0,options.width);
        const auto bottom=clipCoordinate(std::floor(copy.SampleY(request.height-1))+1.0,options.height);
        copy.width=right-copy.left;copy.height=bottom-copy.top;
        Require(copy.width>=0 && copy.height>=0,
            "Translated source depth sample rectangle is inverted");
        const auto bytes=static_cast<VkDeviceSize>(copy.width)*static_cast<VkDeviceSize>(copy.height)*sizeof(float);
        Require(bytes<=maximum-totalBytes,"Native depth request extents exceed their attachment bound");
        copy.byteOffset=totalBytes;totalBytes+=bytes;
        depthReadbacks.push_back(copy);
    }
    // Entirely cropped requests still publish an occluded tile at the next
    // completion boundary, without issuing a zero-sized Vulkan image copy.
    if(!totalBytes)return;
    EnsureDepthReadbackCapacity(totalBytes,maximum);
    Barrier(depth.image,VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL,VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
        VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT|VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT,VK_ACCESS_TRANSFER_READ_BIT,
        VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT|VK_PIPELINE_STAGE_LATE_FRAGMENT_TESTS_BIT|VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT,
        VK_PIPELINE_STAGE_TRANSFER_BIT,VK_IMAGE_ASPECT_DEPTH_BIT);
    for(const auto& copy:depthReadbacks) {
        if(!copy.width || !copy.height)continue;
        VkBufferImageCopy region{};region.imageSubresource={VK_IMAGE_ASPECT_DEPTH_BIT,0,0,1};
        region.bufferOffset=copy.byteOffset;
        region.imageOffset={copy.left,copy.top,0};
        region.imageExtent={static_cast<std::uint32_t>(copy.width),static_cast<std::uint32_t>(copy.height),1};
        vkCmdCopyImageToBuffer(commands,depth.image,VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
            depthStaging.buffer,1,&region);
    }
    Barrier(depth.image,VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL,
        VK_ACCESS_TRANSFER_READ_BIT,VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT|VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT,
        VK_PIPELINE_STAGE_TRANSFER_BIT,VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT|VK_PIPELINE_STAGE_LATE_FRAGMENT_TESTS_BIT|
            VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT,
        VK_IMAGE_ASPECT_DEPTH_BIT);
    VkMemoryBarrier host{};host.sType=VK_STRUCTURE_TYPE_MEMORY_BARRIER;
    host.srcAccessMask=VK_ACCESS_TRANSFER_WRITE_BIT;host.dstAccessMask=VK_ACCESS_HOST_READ_BIT;
    vkCmdPipelineBarrier(commands,VK_PIPELINE_STAGE_TRANSFER_BIT,VK_PIPELINE_STAGE_HOST_BIT,
        0,1,&host,0,nullptr,0,nullptr);
}

void EcstasyVulkanDevice::Storage::PublishDepthTransfers()
{
    // Only a successful GPU completion reaches this method. World, ePoly
    // and particles share the original target Z range in native D32. Read
    // that retained scale directly; clear depth1 is the original zero Z.
    for(const auto& copy:depthReadbacks) {
        const auto& request=copy.request;
        const auto bytes=static_cast<VkDeviceSize>(copy.width)*copy.height*sizeof(float);
        const float* source=nullptr;
        if(bytes) {
            Require(depthStaging.mapped && copy.byteOffset<=depthStaging.size && bytes<=depthStaging.size-copy.byteOffset,
                "Completed source depth tile leaves its retained readback buffer");
            source=static_cast<const float*>(depthStaging.mapped)+copy.byteOffset/sizeof(float);
        }
        auto completedTile=*request.destination;
        bool valid=true;
        for(std::int32_t y=0;y<request.height;++y)for(std::int32_t x=0;x<request.width;++x) {
            const auto sampleX=std::floor(copy.SampleX(x))-copy.left;
            const auto sampleY=std::floor(copy.SampleY(y))-copy.top;
            // Pixels cropped out of the PC attachment cannot count as clear
            // sky. Do not clamp them onto an unrelated border pixel.
            auto value=request.maximumDepth;
            if(source && sampleX>=0 && sampleY>=0 && sampleX<copy.width && sampleY<copy.height) {
                const float sampleDepth=source[static_cast<std::size_t>(sampleY)*
                    static_cast<std::size_t>(copy.width)+static_cast<std::size_t>(sampleX)];
                if(!std::isfinite(sampleDepth) || sampleDepth<0.0f || sampleDepth>1.0f) {valid=false;continue;}
                const double sourceZ=request.sourceDepthDirect?sampleDepth:1.0-static_cast<double>(sampleDepth);
                value=static_cast<std::uint32_t>(std::llround(sourceZ*request.maximumDepth));
            }
            completedTile.values[static_cast<std::size_t>(y)*static_cast<std::size_t>(request.width)+
                static_cast<std::size_t>(x)]=value;
        }
        Require(valid,"Completed source depth tile has a singular projection");
        completedTile.bounds=request.sampleBounds;
        *request.destination=completedTile;
    }
    depthReadbacks.clear();
}

void EcstasyVulkanDevice::Storage::BeginRecordedCommands()
{
    VkCommandBufferBeginInfo begin{};begin.sType=VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;begin.flags=VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
    vkRequired(vkBeginCommandBuffer(commands,&begin),"vkBeginCommandBuffer");
    if(timestampQueries) {
        vkCmdResetQueryPool(commands,timestampQueries,0,2);
        vkCmdWriteTimestamp(commands,VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT,timestampQueries,0);
    }
}

bool EcstasyVulkanDevice::Storage::RenderPreparedImage()
{
    if(!CanRenderPrepared())return false;
    const auto started=std::chrono::steady_clock::now();
    const auto previous=statistics;
    statistics={};statistics.gpuMilliseconds=previous.gpuMilliseconds;
    statistics.completedGpuFrame=previous.completedGpuFrame;statistics.gpuTimeAvailable=previous.gpuTimeAvailable;
    statistics.availableCpuThreads=previous.availableCpuThreads;statistics.nativeBatchBytes=sizeof(VkDrawBatch);
    statistics.presentationTarget=swapchain!=VK_NULL_HANDLE;statistics.reusedPreparation=true;
    const auto serial=++nextSubmission;
    statistics.queueWaitMilliseconds=queueDispatch->Enqueue({VK_NULL_HANDLE,VK_NULL_HANDLE,serial,PresentationSource()});
    statistics.submittedFrame=serial;
    statistics.recordSubmitMilliseconds=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-started).count();
    CollectQueueResults();return true;
}

void EcstasyVulkanDevice::Storage::SubmitRecordedCommands()
{
    if(timestampQueries)vkCmdWriteTimestamp(commands,VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT,timestampQueries,1);
    vkRequired(vkEndCommandBuffer(commands),"vkEndCommandBuffer");
    vkRequired(vkResetFences(device,1,&fence),"vkResetFences");
    if(++presentationGeneration==0) {presentationGeneration=1;queueDispatch->InvalidateImages();}
    const auto serial=++nextSubmission;
    statistics.queueWaitMilliseconds+=queueDispatch->Enqueue({commands,fence,serial,PresentationSource()});
    sceneSubmission=serial;statistics.submittedFrame=serial;nativeSubmissionPending=true;
    if(timestampQueries)querySubmission=serial;
}

void EcstasyVulkanDevice::Storage::CollectQueueResults()
{
    const auto result=queueDispatch->Snapshot();VkNativeQueueDispatch::Check(result);
    statistics.asynchronousPresentation=true;statistics.acceptedPresentCount=result.accepted;
    statistics.presentationFenceSync=presentFenceSync;
    statistics.drawDataStaged=stagedDrawData;
    statistics.drawDataDeviceLocal=(drawDataMemoryFlags&VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT)!=0;
    statistics.pcieLinkGeneration=pcieLink.generation;statistics.pcieLinkWidth=pcieLink.width;
    statistics.queueOnWindowThread=queueDispatch->OnWindowThread();
    statistics.nativePresentMode=static_cast<std::uint32_t>(nativePresentMode);
    statistics.queueCompletedJobs=result.jobs-queueStatistics.jobs;
    statistics.queueSubmitMilliseconds=static_cast<double>(result.submitNanoseconds-queueStatistics.submitNanoseconds)*1.0e-6;
    statistics.presentMilliseconds=static_cast<double>(result.presentNanoseconds-queueStatistics.presentNanoseconds)*1.0e-6;
    statistics.acquireMilliseconds=static_cast<double>(result.acquireNanoseconds-queueStatistics.acquireNanoseconds)*1.0e-6;
    statistics.acquireHostWaitMilliseconds=static_cast<double>(result.acquireWaitNanoseconds-queueStatistics.acquireWaitNanoseconds)*1.0e-6;
    statistics.presentRecycleWaitMilliseconds=static_cast<double>(result.recycleWaitNanoseconds-queueStatistics.recycleWaitNanoseconds)*1.0e-6;
    statistics.presentationBlits=result.blits-queueStatistics.blits;
    statistics.presentationImageReuses=result.reuses-queueStatistics.reuses;
    statistics.presentationRetireBatches=result.retireBatches-queueStatistics.retireBatches;
    queueStatistics=result;
    if(result.recreateAt>handledRecreate) {
        handledRecreate=result.recreateAt;queueNeedsRecreation=true;
    }
}

bool EcstasyVulkanDevice::Storage::Render(EcstasyFrame* frame)
{
    RefreshQueueState();
    if(queueNeedsRecreation) {
        DrainQueue();
        vkRequired(vkDeviceWaitIdle(device),"vkDeviceWaitIdle(async swapchain recreate)");CloseTargets();CreateTargets();
        queueNeedsRecreation=false;
        if(!frame)return false;
    }
    const bool reuse=frame==nullptr;
    if(reuse)return RenderPreparedImage();
    else {
        Require(frame->State()==EcstasyFrame::Phase::Ready,"Vulkan accepts only a sealed original frame");
        CapturePreparedInputs(*frame);
    }
    using Clock=std::chrono::steady_clock;
    textureCopies.clear();textureCopyRegions.clear();textureUploadBarriers.clear();
    const auto renderBegin=Clock::now();
    const auto milliseconds=[](Clock::duration duration) {return std::chrono::duration<double,std::milli>(duration).count();};
    const auto lastGpu=statistics.gpuMilliseconds;
    const auto lastGpuFrame=statistics.completedGpuFrame;
    const auto lastGpuAvailable=statistics.gpuTimeAvailable;
    statistics={};statistics.gpuMilliseconds=lastGpu;statistics.completedGpuFrame=lastGpuFrame;
    statistics.gpuTimeAvailable=lastGpuAvailable;
    statistics.presentationTarget=swapchain!=VK_NULL_HANDLE;
    statistics.availableCpuThreads=NativeSceneEffectiveHardwareConcurrency();
    statistics.deviceGeneratedCommands=nativeGeneratedCommands;
    retainFrameDrawCommands=options.retainDrawCommands && options.parallelCommandRecording &&
        nativeMultiDraw && statistics.availableCpuThreads>1;
    statistics.nativeBatchBytes=sizeof(VkDrawBatch);
    statistics.reusedPreparation=reuse;
    statistics.drawDataStaged=stagedDrawData;
    statistics.drawDataDeviceLocal=(drawDataMemoryFlags&VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT)!=0;
    ClearDecodedUploads();
    if(!reuse)BeginGather();

    auto& data=gatheredVertices;auto& elementIndices=gatheredIndices;auto& batches=gatheredBatches;
    std::optional<VkNativeFrameTextureReferences> frameTextures;
    if(frame)frameTextures.emplace(frame->Commands(),referencedTextures);
    bool gatherAttempted=false;
    bool hasIndirectDraws=false;
    const auto prepare=[&] {
        if(gatherAttempted)BeginGather();
        gatherAttempted=true;
        data.clear();elementIndices.clear();batches.clear();gatheredGlyphBounds.clear();gatheredGlyphBounds.push_back({});
        const auto begin=Clock::now();
        Gather(*frame,data,elementIndices,batches);
        hasIndirectDraws=PlanDraws();
        preparedFrame.fog=PlanFogDepth(targetDraws[0]);
        PrepareDrawPipelines(preparedFrame.fog);
        statistics.gatherMilliseconds+=milliseconds(Clock::now()-begin);
    };
    auto mirrorPixels=frame ? MirrorPresentation(*frame):EcstasyNativeMirrorPresentation{};
    bool prepared=false;
    if(nativeSubmissionPending)queueDispatch->EnsureSubmitted(sceneSubmission);
    const auto previousStatus=nativeSubmissionPending ? vkGetFenceStatus(device,fence):VK_SUCCESS;
    if(previousStatus!=VK_NOT_READY)vkRequired(previousStatus,"vkGetFenceStatus(previous native submission)");
    else if(frame) {
        if(CanGatherBeforeCompletion(*frame,mirrorPixels,*frameTextures)) {
            gatheredTextureKeys.clear();gatheredTextureKeys.reserve(textures.size());
            for(const auto& texture:textures)gatheredTextureKeys.push_back({texture.source,texture.repeatedPadding});
            prepare();prepared=true;statistics.gatheredBeforeFence=true;
        } else {
            const auto begin=Clock::now();
            DecodeUploadsBeforeFence(*frameTextures);
            statistics.gatherMilliseconds+=milliseconds(Clock::now()-begin);
        }
    }
    // A completed/no previous submission used to decode every first-use
    // texture serially inside Gather. Prepare the same bounded immutable
    // inputs through the shared CPU pool on cold scenes too. GPU image
    // creation/upload and descriptor publication keep their original order.
    if(frame && !prepared && decodedBeforeFence.empty() && previousStatus==VK_SUCCESS) {
        const auto begin=Clock::now();
        DecodeUploadsBeforeFence(*frameTextures);
        statistics.gatherMilliseconds+=milliseconds(Clock::now()-begin);
    }
    bool completedSubmission=false;
    if(nativeSubmissionPending) {
        if(previousStatus==VK_NOT_READY) {
            const auto waitBegin=Clock::now();
            WaitSceneFence(fence,"vkWaitForFences(previous native submission)");
            statistics.fenceWaitMilliseconds=milliseconds(Clock::now()-waitBegin);
        }
        PublishGpuTime();
        nativeSubmissionPending=false;
        ++completedFrameSerial;
        completedSubmission=true;
    }
    // Target recreation above retires its depth requests before any completed
    // source samples can be published into a replacement target.
    if(completedSubmission)PublishDepthTransfers();
    // The previous GPU submission is complete, so its mapped/staging memory
    // and command buffer can now be reused without an in-flight hazard.
    ClearFrameAllocations();
    vkRequired(vkResetCommandBuffer(commands,0),"vkResetCommandBuffer");
    ResetRecordingLanes();
    if(frame) {
        const auto previousTextureCount=textures.size();
        const bool texturesReindexed=RetireUnusedTextures(*frameTextures);
        statistics.textureRetirements=previousTextureCount-textures.size();
        if(prepared && texturesReindexed) {
            RemapGatheredTextures(batches);statistics.preparedTextureRemap=true;
        }
        preparedFrame.textureKeys=frameTextures->Get().size();
        const auto begin=Clock::now();
        PrepareDecodedImages();
        statistics.gatherMilliseconds+=milliseconds(Clock::now()-begin);
    }
    // With no source mutation, every cached native descriptor remains live.
    // Retirement runs at the next genuine source capture, after its fence;
    // repeated submissions never dereference retained TextureInfo tokens.
    CreateSampledTarget(0,options.width,options.height);
    // Frames without a rear-view owner do not need a captured source extent.
    // Only the mirror uses its selected native raster size; the environment
    // targets and their texture coordinates keep their authored extents.
    auto& destinations=preparedFrame.destinations;
    if(frame) {
        std::array<const EcstasyRenderTarget*,15> attachedTargets{};
        const auto attachTarget=[&](const EcstasyRenderTarget& target) {
            const auto id=target.id;
            Require(static_cast<std::size_t>(id)<attachedTargets.size(),"Vulkan target has an invalid owner");
            auto& attached=attachedTargets[static_cast<std::size_t>(id)];
            if(attached==&target)return;
            CreateSampledTarget(id,
                id==7 ? mirrorPixels.rasterWidth:static_cast<std::uint32_t>(target.width),
                id==7 ? mirrorPixels.rasterHeight:static_cast<std::uint32_t>(target.height));
            attached=&target;
        };
        for(const auto& draw:frame->Commands()) {
            Require(draw.target,"Vulkan draw has no retained destination");
            if(draw.kind==EcstasyDrawKind::DepthOfFieldPass)CreateFocusTargets();
            const auto id=draw.target->id>=7 ? draw.target->id:0;
            if(id)attachTarget(*draw.target);
            if(draw.sampledTarget && draw.sampledTarget->id>=7)attachTarget(*draw.sampledTarget);
        }
    }
    BeginRecordedCommands();
    InitializeSampledTargets();
    // Preserve the previous drawn scene for all presentations of this
    // logical step. Repeated presents must not feed their blended output
    // back into either temporal image.
    const bool advanceTemporalImages=!hasFrame || frame->AdvancesPresentation();
    const auto historyReaders=preparedFrame.historyReaders;
    if(advanceTemporalImages && historyReaders.display && hasFrame) {
        CopyHistory(0,color.image,false);
    }
    if(advanceTemporalImages && historyReaders.environment) {
        auto previousEnvironment=renderedTargets.find(14);
        if(previousEnvironment!=renderedTargets.end() && previousEnvironment->second.initialized) {
            CopyHistory(14,previousEnvironment->second.color.image,true);
        }
    }
    const auto& nextDepthTransfers=preparedFrame.depthTransfers;
    // Staging belongs to the native presenter, not to a gameplay/resource
    // owner. Reuse its capacity after each completed frame; source geometry
    // and captured draw values are rebuilt for each changed source state.
    // Display passes still run for unchanged presentations.
    if(!prepared)prepare();
    FlushTextureCopies();
    if(batchTextureCapacity)UploadBatchTextures();
    PrepareTrackDescriptors(batches);
    ClearDecodedUploads();
    // Prepare feedback descriptors before recording any draw that needs them.
    for(const auto& batch:batches)if(batch.feedbackGroup) {
        const auto* source=batch.textureFunction==10 ? &textures.at(batch.texture):nullptr;
        CreateFeedback(batch.target,source);
    }
    VkDrawBatch antialiasing;
    const auto& picture=nativeRenderSettings();
    const bool fxaa=options.antialiasing==EcstasyAntialiasing::Fxaa;
    const bool colorCorrection=picture.brightness!=0 || picture.contrast!=100 || picture.gamma!=100;
    const bool useSmaa=options.antialiasing==EcstasyAntialiasing::SmaaHigh ||
        options.antialiasing==EcstasyAntialiasing::SmaaUltra;
    if(useSmaa) {
        CreateFeedback(0,nullptr);
        CreateSmaa();
    }
    if(fxaa || colorCorrection) {
        CreateFeedback(0,nullptr);
        antialiasing.first=static_cast<std::uint32_t>(data.size());antialiasing.count=3;
        antialiasing.postProcess=true;antialiasing.blend=0x00000202u; antialiasing.textureFunction=fxaa?4:11;antialiasing.minification=-1;
        antialiasing.viewport={0,0,static_cast<float>(options.width),static_cast<float>(options.height),0,1};
        antialiasing.scissor={{0,0},{options.width,options.height}};
        data.push_back({{{-1,-1,0,1}},{{0,0,1}},{{1,1,1,1}},{{0,0}}});
        data.push_back({{{3,-1,0,1}},{{2,0,1}},{{1,1,1,1}},{{0,0}}});
        data.push_back({{{-1,3,0,1}},{{0,2,1}},{{1,1,1,1}},{{0,0}}});
    }

    const auto vertexDataBytes=static_cast<VkDeviceSize>(data.size()*sizeof(VkVertex));
    const auto vertexBytes=std::max<VkDeviceSize>(vertexDataBytes,4);
    const auto hostFlags=VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT|VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;
    const bool staged=geometryMemory==GeometryMemory::StagedDeviceLocal;
    const auto directFlags=geometryMemory==GeometryMemory::LocalCoherent ?
        hostFlags|VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT:hostFlags;
    residentPendingUploads.clear();residentCopies.clear();
    VkDeviceSize residentUploadBytes=0;
    if(!residentGeometry.Active().empty()) {
        const auto capacity=static_cast<VkDeviceSize>(residentGeometry.Capacity()*VkResidentGeometryCache::SlotBytes);
        if(residentVertices.size<capacity ||
            (staged ? residentStaging.size<capacity || !residentStaging.mapped:!residentVertices.mapped)) {
            Destroy(residentVertices);Destroy(residentStaging);residentGeometry.InvalidateUploads();
            CreateBuffer(residentVertices,capacity,VK_BUFFER_USAGE_VERTEX_BUFFER_BIT|
                (staged ? VK_BUFFER_USAGE_TRANSFER_DST_BIT:0),
                staged ? VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT:directFlags,!staged);
            if(staged)CreateBuffer(residentStaging,capacity,VK_BUFFER_USAGE_TRANSFER_SRC_BIT,hostFlags,true);

        }
        for(const auto slot:residentGeometry.Active()) {
            const auto& entry=residentGeometry.Entry(slot);
            Require(entry.prepared,"Resident geometry upload has unfinished vertex preparation");
            if(entry.uploaded)continue;
            const auto offset=static_cast<VkDeviceSize>(slot)*VkResidentGeometryCache::SlotBytes;
            const auto bytes=static_cast<VkDeviceSize>(entry.count)*sizeof(VkVertex);
            auto* mapped=static_cast<std::byte*>(staged ? residentStaging.mapped:residentVertices.mapped);
            std::memcpy(mapped+static_cast<std::size_t>(offset),entry.payload->shadow.data(),static_cast<std::size_t>(bytes));
            residentCopies.push_back({offset,offset,bytes});residentPendingUploads.push_back(slot);
            residentUploadBytes+=bytes;
        }
        if(staged && !residentCopies.empty()) {
            // One recording command carries all dirty slots. No Vulkan buffer,
            // allocation or pipeline barrier is created for an individual strip.
            vkCmdCopyBuffer(commands,residentStaging.buffer,residentVertices.buffer,
                static_cast<std::uint32_t>(residentCopies.size()),residentCopies.data());
        }
    }
    residentIndexPendingUploads.clear();residentFixedIndexPendingUploads.clear();residentIndexCopies.clear();
    VkDeviceSize residentIndexUploadBytes=0;
    if((!gatheredFixedIndexSlots.empty() || !residentIndexCache.Active().empty())) {
        const auto fixedCount=residentGeometry.FixedIndexCount();
        const auto capacity=static_cast<VkDeviceSize>(fixedCount+residentIndexCache.Capacity())*sizeof(std::uint32_t);
        if(residentIndices.size<capacity ||
            (staged ? residentIndexStaging.size<capacity || !residentIndexStaging.mapped:!residentIndices.mapped)) {
            Destroy(residentIndices);Destroy(residentIndexStaging);
            residentGeometry.InvalidateIndexUploads();residentIndexCache.InvalidateUploads();
            CreateBuffer(residentIndices,capacity,VK_BUFFER_USAGE_INDEX_BUFFER_BIT|
                (staged ? VK_BUFFER_USAGE_TRANSFER_DST_BIT:0),
                staged ? VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT:directFlags,!staged);
            if(staged)CreateBuffer(residentIndexStaging,capacity,VK_BUFFER_USAGE_TRANSFER_SRC_BIT,hostFlags,true);
        }
        auto* mapped=static_cast<std::byte*>(staged ? residentIndexStaging.mapped:residentIndices.mapped);
        const auto upload=[&](std::uint32_t first,const std::uint32_t* data,std::size_t count) {
            const auto offset=static_cast<VkDeviceSize>(first)*sizeof(*data);
            const auto bytes=static_cast<VkDeviceSize>(count)*sizeof(*data);
            std::memcpy(mapped+static_cast<std::size_t>(offset),data,static_cast<std::size_t>(bytes));
            if(staged)residentIndexCopies.push_back({offset,offset,bytes});
            residentIndexUploadBytes+=bytes;
        };
        for(const auto slot:gatheredFixedIndexSlots) {
            const auto& entry=residentGeometry.Entry(slot);
            if(entry.indicesUploaded)continue;
            upload(slot*VkResidentGeometryCache::IndicesPerSlot,entry.payload->indices.data(),entry.indexCount);
            residentFixedIndexPendingUploads.push_back(slot);
        }
        for(auto* entry:residentIndexCache.Active()) {
            if(entry->uploaded)continue;
            upload(fixedCount+entry->first,entry->shadow.data(),entry->shadow.size());
            residentIndexPendingUploads.push_back(entry);
        }
        if(staged && !residentIndexCopies.empty())
            vkCmdCopyBuffer(commands,residentIndexStaging.buffer,residentIndices.buffer,
                static_cast<std::uint32_t>(residentIndexCopies.size()),residentIndexCopies.data());
    }
    if(!gatheredTrackUv.empty()) {
        const auto bytes=static_cast<VkDeviceSize>(gatheredTrackUv.size()*sizeof(VkTrackUv));
        if(trackUvBuffer.size<bytes) {
            Destroy(trackUvBuffer);CreateBuffer(trackUvBuffer,(bytes+65535)&~VkDeviceSize(65535),VK_BUFFER_USAGE_VERTEX_BUFFER_BIT,hostFlags,true);
        }
        std::memcpy(trackUvBuffer.mapped,gatheredTrackUv.data(),static_cast<std::size_t>(bytes));
    }
    residentTrackUvPendingUploads.clear();residentTrackUvCopies.clear();
    VkDeviceSize residentTrackUvUploadBytes=0;
    for(const auto slot:residentGeometry.Active()) {
        const auto& entry=residentGeometry.Entry(slot);
        if(!entry.source->pcTrack)continue;
        Require(entry.prepared && entry.payload->trackUv,"Resident source track lost its extra UV owner");
        const auto capacity=static_cast<VkDeviceSize>(residentGeometry.Capacity()*
            VkResidentGeometryCache::VerticesPerSlot*sizeof(VkTrackUv));
        if(residentTrackUv.size<capacity ||
            (staged ? residentTrackUvStaging.size<capacity || !residentTrackUvStaging.mapped:!residentTrackUv.mapped)) {
            Destroy(residentTrackUv);Destroy(residentTrackUvStaging);residentGeometry.InvalidateTrackUvUploads();
            CreateBuffer(residentTrackUv,capacity,VK_BUFFER_USAGE_VERTEX_BUFFER_BIT|
                (staged ? VK_BUFFER_USAGE_TRANSFER_DST_BIT:0),
                staged ? VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT:directFlags,!staged);
            if(staged)CreateBuffer(residentTrackUvStaging,capacity,VK_BUFFER_USAGE_TRANSFER_SRC_BIT,hostFlags,true);
        }
        if(entry.trackUvUploaded)continue;
        const auto offset=static_cast<VkDeviceSize>(slot)*VkResidentGeometryCache::VerticesPerSlot*sizeof(VkTrackUv);
        const auto bytes=static_cast<VkDeviceSize>(entry.count)*sizeof(VkTrackUv);
        auto* mapped=static_cast<std::byte*>(staged ? residentTrackUvStaging.mapped:residentTrackUv.mapped);
        std::memcpy(mapped+static_cast<std::size_t>(offset),entry.payload->trackUv->data(),static_cast<std::size_t>(bytes));
        residentTrackUvCopies.push_back({offset,offset,bytes});residentTrackUvPendingUploads.push_back(slot);
        residentTrackUvUploadBytes+=bytes;
    }
    if(staged && !residentTrackUvCopies.empty())
        vkCmdCopyBuffer(commands,residentTrackUvStaging.buffer,residentTrackUv.buffer,
            static_cast<std::uint32_t>(residentTrackUvCopies.size()),residentTrackUvCopies.data());
    const bool grewVertices=vertices.size<vertexBytes;
    if(grewVertices) {
        const auto capacity=std::max(vertexBytes,vertices.size+vertices.size/2);
        Require(capacity<=std::numeric_limits<VkDeviceSize>::max()-65535,"Native vertex capacity overflow");
        const auto aligned=(capacity+65535)&~VkDeviceSize(65535);
        Destroy(vertices);Destroy(vertexStaging);
        CreateBuffer(vertices,aligned,VK_BUFFER_USAGE_VERTEX_BUFFER_BIT|
            (staged ? VK_BUFFER_USAGE_TRANSFER_DST_BIT:0),staged ? VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT:directFlags,!staged);
        if(staged)CreateBuffer(vertexStaging,aligned,VK_BUFFER_USAGE_TRANSFER_SRC_BIT,hostFlags,true);

    }
    const bool uploadVertices=vertexDataBytes!=0;
    if(uploadVertices) {
        std::memcpy(staged ? vertexStaging.mapped:vertices.mapped,data.data(),
            static_cast<std::size_t>(vertexDataBytes));
        if(staged) {
            const VkBufferCopy copy{0,0,vertexDataBytes};
            vkCmdCopyBuffer(commands,vertexStaging.buffer,vertices.buffer,1,&copy);
        }
    }
    const auto indexBytes=static_cast<VkDeviceSize>(elementIndices.size()*sizeof(std::uint32_t));
    const bool grewIndices=indices.size<indexBytes;
    if(grewIndices) {
        const auto capacity=std::max(indexBytes,indices.size+indices.size/2);
        Require(capacity<=std::numeric_limits<VkDeviceSize>::max()-65535,"Native index capacity overflow");
        const auto aligned=(capacity+65535)&~VkDeviceSize(65535);
        Destroy(indices);Destroy(indexStaging);
        CreateBuffer(indices,aligned,VK_BUFFER_USAGE_INDEX_BUFFER_BIT|
            (staged ? VK_BUFFER_USAGE_TRANSFER_DST_BIT:0),staged ? VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT:directFlags,!staged);
        if(staged)CreateBuffer(indexStaging,aligned,VK_BUFFER_USAGE_TRANSFER_SRC_BIT,hostFlags,true);

    }
    const bool uploadIndices=indexBytes!=0;
    if(uploadIndices) {
        std::memcpy(staged ? indexStaging.mapped:indices.mapped,elementIndices.data(),
            static_cast<std::size_t>(indexBytes));
        if(staged) {
            const VkBufferCopy copy{0,0,indexBytes};
            vkCmdCopyBuffer(commands,indexStaging.buffer,indices.buffer,1,&copy);
        }
    }
    if(staged && (uploadVertices || uploadIndices || residentUploadBytes || residentIndexUploadBytes || residentTrackUvUploadBytes)) {
        VkBufferMemoryBarrier barriers[5]{};
        std::uint32_t count{};
        const auto addBarrier=[&](VkBuffer buffer,VkDeviceSize bytes,VkAccessFlags access) {
            auto& barrier=barriers[count++];barrier.sType=VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER;
            barrier.srcAccessMask=VK_ACCESS_TRANSFER_WRITE_BIT;barrier.dstAccessMask=access;
            barrier.srcQueueFamilyIndex=VK_QUEUE_FAMILY_IGNORED;
            barrier.dstQueueFamilyIndex=VK_QUEUE_FAMILY_IGNORED;
            barrier.buffer=buffer;barrier.offset=0;barrier.size=bytes;
        };
        if(uploadVertices)addBarrier(vertices.buffer,vertexDataBytes,VK_ACCESS_VERTEX_ATTRIBUTE_READ_BIT);
        if(uploadIndices)addBarrier(indices.buffer,indexBytes,VK_ACCESS_INDEX_READ_BIT);
        if(residentUploadBytes)addBarrier(residentVertices.buffer,residentVertices.size,VK_ACCESS_VERTEX_ATTRIBUTE_READ_BIT);
        if(residentIndexUploadBytes)addBarrier(residentIndices.buffer,residentIndices.size,VK_ACCESS_INDEX_READ_BIT);
        if(residentTrackUvUploadBytes)addBarrier(residentTrackUv.buffer,residentTrackUv.size,VK_ACCESS_VERTEX_ATTRIBUTE_READ_BIT);
        vkCmdPipelineBarrier(commands,VK_PIPELINE_STAGE_TRANSFER_BIT,VK_PIPELINE_STAGE_VERTEX_INPUT_BIT,
            0,0,nullptr,count,barriers,0,nullptr);
    }
    const auto glyphBytes=static_cast<VkDeviceSize>(gatheredGlyphBounds.size()*sizeof(gatheredGlyphBounds[0]));
    statistics.residentVertexUploadBytes=residentUploadBytes+residentTrackUvUploadBytes;
    statistics.transientVertexUploadBytes=vertexDataBytes;
    statistics.transientIndexUploadBytes=elementIndices.size()*sizeof(std::uint32_t);
    Require(glyphBytes<=properties.limits.maxStorageBufferRange,
        "Native frame shading/transform/glyph data exceeds the physical device storage-buffer range");
    bool grewGlyphTable=false;
    if(glyphBounds.size<glyphBytes || gatheredGlyphBounds.size()>1)
        grewGlyphTable=UploadDrawData(glyphBounds,frameDataStaging,gatheredGlyphBounds.data(),glyphBytes,
            properties.limits.maxStorageBufferRange,VK_BUFFER_USAGE_STORAGE_BUFFER_BIT,VK_ACCESS_SHADER_READ_BIT,
            VK_PIPELINE_STAGE_VERTEX_SHADER_BIT|VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT,"frame-data",&frameUploadCache);
    if(grewGlyphTable) {
        const VkDescriptorBufferInfo info{glyphBounds.buffer,0,glyphBounds.size};
        VkWriteDescriptorSet write{};write.sType=VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;write.dstSet=frameDescriptor;
        write.descriptorCount=1;write.descriptorType=VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;write.pBufferInfo=&info;
        WriteDescriptors(1,&write);
    }
    vkCmdBindDescriptorSets(commands,VK_PIPELINE_BIND_POINT_GRAPHICS,pipelineLayout,1,1,&frameDescriptor,0,nullptr);

    VkClearValue clear[2]{};clear[0].color.float32[3]=1;clear[1].depthStencil.depth=frame->SourceDepthDirect()?0.0f:1.0f;
    // The CPU draw plan was built from the final index spans during Gather.
    // Only the mapped GPU upload requires the completed previous fence.
    auto& indirectOffsets=preparedFrame.indirectOffsets;
    if(hasIndirectDraws) {
        const auto bytes=static_cast<VkDeviceSize>(nativeDrawCommands.size())*sizeof(VkDrawIndexedIndirectCommand);
        if(bytes)UploadDrawData(indirectCommands,indirectStaging,nativeDrawCommands.data(),bytes,
            std::numeric_limits<VkDeviceSize>::max(),VK_BUFFER_USAGE_INDIRECT_BUFFER_BIT,
            VK_ACCESS_INDIRECT_COMMAND_READ_BIT|(nativeGeneratedCommands?VK_ACCESS_COMMAND_PREPROCESS_READ_BIT_EXT:0),
            VK_PIPELINE_STAGE_DRAW_INDIRECT_BIT|(nativeGeneratedCommands?VK_PIPELINE_STAGE_COMMAND_PREPROCESS_BIT_EXT:0),"indirect",&indirectUploadCache);
    }
    BuildGeneratedCommands();
    // Complete resource creation and any recording invalidation BEFORE the
    // first secondary is linked into this primary. A later lane reset would
    // also invalidate the primary that already references those buffers.
    const auto mainFogPlan=preparedFrame.fog;
    if(mainFogPlan.present)CreateFogDepth(mainFogPlan.direct);
    std::uint64_t executedDrawCommands{};
    std::set<std::thread::id> recordingThreads;
    const auto recordPass=[&](std::int32_t id) {
        const auto width=id ? renderedTargets.at(id).width:options.width;
        const auto height=id ? renderedTargets.at(id).height:options.height;
        const auto& packets=targetDraws[static_cast<std::size_t>(id)];
        const auto fogPlan=id==0 ? mainFogPlan:VkFogDepthPlan{};
        const auto& preparedPipelines=preparedTargetPipelines[static_cast<std::size_t>(id)];
        Require(preparedPipelines.size()==packets.size(),"Prepared pipeline selection lost its native packet range");
        const auto recordRange=[&](auto& recorder,
            std::size_t firstPacket,std::size_t lastPacket)->std::uint64_t {
            VkBuffer activeVertexBuffer=VK_NULL_HANDLE,activeIndexBuffer=VK_NULL_HANDLE,activeTrackUvBuffer=VK_NULL_HANDLE;
            VkPipeline activePipeline{};VkDescriptorSet activeDescriptor{},activeMaterialTable{};
            const VkDrawBatch* previous{};
            VkNativeDrawPush previousPush{};
            std::uint64_t drawsRecorded{};
            // Secondary command buffers inherit no draw state. Bind every
            // required set and dynamic state locally, including frame data.
            recorder.Descriptor(pipelineLayout,1,frameDescriptor);
            for(std::size_t packetIndex=firstPacket;packetIndex<lastPacket;++packetIndex) {
                const auto& batch=*packets[packetIndex];
                if(batch.sourceViewportClear) {
                    // A true attachment operation, including in retained
                    // secondaries. Its exact rectangle is in the command key;
                    // it owns no pipeline, texture, vertex or resident slot.
                    recorder.SourceViewportClear(batch.scissor,frame->SourceDepthDirect()?0.0f:1.0f);
                    continue;
                }
                if(!batch.particleQuads) {
                    const auto vertexBuffer=batch.residentGeometry ? residentVertices.buffer:vertices.buffer;
                    Require(vertexBuffer!=VK_NULL_HANDLE,"Vulkan draw lost its selected vertex storage");
                    if(vertexBuffer!=activeVertexBuffer) {
                        recorder.Vertex(vertexBuffer);
                        activeVertexBuffer=vertexBuffer;
                    }
                }
                if(batch.pcTrack) {
                    const auto extraBuffer=batch.residentGeometry ? residentTrackUv.buffer:trackUvBuffer.buffer;
                    Require(extraBuffer!=VK_NULL_HANDLE,"Source track draw lost its selected extra UV storage");
                    if(extraBuffer!=activeTrackUvBuffer) {recorder.VertexExtra(extraBuffer);activeTrackUvBuffer=extraBuffer;}
                }
                const auto pipeline=preparedPipelines[packetIndex];
                if(pipeline!=activePipeline) {
                    recorder.Pipeline(pipeline);
                    activePipeline=pipeline;
                }
                if(!previous || std::memcmp(&previous->viewport,&batch.viewport,sizeof(batch.viewport))) {
                    recorder.Viewport(batch.viewport);
                }
                if(!previous || std::memcmp(&previous->scissor,&batch.scissor,sizeof(batch.scissor))) {
                    recorder.Scissor(batch.scissor);
                }
                if(!previous || previous->blendConstant!=batch.blendConstant) {
                    recorder.Blend(batch.blendConstant);
                }
                if(previous && previous->pcTrack && !batch.pcTrack) {
                    // The dedicated set0 layout invalidates higher legacy sets.
                    // Restore frame data and force material-table rebinding when
                    // a native car/effect follows imported track geometry.
                    recorder.Descriptor(pipelineLayout,1,frameDescriptor);
                    activeDescriptor=VK_NULL_HANDLE;activeMaterialTable=VK_NULL_HANDLE;
                }
                const auto drawLayout=batch.pcTrack?trackPipelineLayout:pipelineLayout;
                VkDescriptorSet descriptor{};
                if(batch.pcTrack)descriptor=batch.trackDescriptor;
                else if(batch.texturePage!=VkDrawBatch::NoTexturePage) {
                    const auto table=texturePages[batch.texturePage].descriptor;
                    Require(table,"Indexed material draw has no uploaded texture table");
                    if(table!=activeMaterialTable) {
                        recorder.Descriptor(pipelineLayout,2,table);
                        activeMaterialTable=table;
                    }
                } else if(batch.textureFunction==9)descriptor=renderedTargets.at(id).feedbackDescriptor;
                else if(batch.textureFunction==10)descriptor=renderedTargets.at(id).filterFeedbackDescriptor;
                else if(batch.textureFunction==5 || batch.textureFunction==6)
                    descriptor=fogPlan.direct ? fogSourceDescriptor:fogDepth.descriptor;
                else if(batch.textureFunction==8)descriptor=focusBlur.descriptor;
                else if(batch.sampledTarget<0)descriptor=textures[batch.texture].descriptor;
                else {
                    const auto& source=renderedTargets.at(batch.sampledTarget);
                    descriptor=batch.sampledPreviousFrame ? source.previousDescriptor:source.descriptor;
                }
                if(descriptor && descriptor!=activeDescriptor) {
                    recorder.Descriptor(drawLayout,0,descriptor);
                    activeDescriptor=descriptor;
                }
                VkNativeDrawPush push{};
                push.function=batch.textureFunction;push.test=batch.alphaTest;
                push.scale=batch.lodScale;push.minification=batch.minification;
                if(batch.particleQuads)push.shadingIndex=batch.first;
                else if(batch.nativeGpuPosition || batch.pcTrack) {
                    if(batch.nativeIndirectCount) {
                        push.nativePositionMode=options.compactInstanceRecords ? 3:2;
                        if(batch.nativeGpuPosition&8)push.nativePositionMode|=8;
                    }
                    else {
                        push.localToClip=*batch.nativeLocalToClip;
                        push.clipMapping=batch.nativeClipMapping;
                        push.nativePositionMode=1;
                        push.textureQScale=batch.nativeTextureQScale;
                        push.shadingIndex=batch.nativeShadingIndex;
                        push.lodBias=batch.nativeLodBias;
                    }
                    if(options.streamLodBias)push.nativePositionMode|=4;
                }
                if(batch.pcTrack) {
                    // Dedicated track shaders use these otherwise unused first
                    // eight push bytes for the source time-dependent UV offset.
                    std::memcpy(&push.function,batch.trackScroll.data(),sizeof(batch.trackScroll));
                    recorder.PushTrack(trackPipelineLayout,VkTrackDrawPush{push,batch.trackFog});previousPush=push;
                } else if(!previous || previous->pcTrack || std::memcmp(&previousPush,&push,sizeof(push))) {
                    recorder.Push(drawLayout,push);previousPush=push;
                }
                if(batch.indexed) {
                    const auto indexBuffer=batch.residentIndices ? residentIndices.buffer:indices.buffer;
                    Require(indexBuffer!=VK_NULL_HANDLE,"Vulkan draw lost its selected index storage");
                    if(indexBuffer!=activeIndexBuffer) {
                        recorder.Index(indexBuffer);activeIndexBuffer=indexBuffer;

                    }
                    // The capture pass already found the exact-state run.
                    // recordRange is bounded by render-pass/feedback cuts
                    // and its secondary command-buffer lane.
                    const auto groupCount=batch.nativeIndirectCount ? static_cast<std::uint32_t>(
                        std::min<std::size_t>({batch.nativeIndirectCount,
                            properties.limits.maxDrawIndirectCount,lastPacket-packetIndex})):1u;
                    if(groupCount>1 || (retainFrameDrawCommands && batch.nativeIndirectCount)) {
                        const auto offset=indirectOffsets[static_cast<std::size_t>(id)]+
                            static_cast<VkDeviceSize>(packetIndex)*sizeof(VkDrawIndexedIndirectCommand);
                        Require(offset+VkDeviceSize(groupCount)*sizeof(VkDrawIndexedIndirectCommand)<=indirectCommands.size,
                            "Native indirect draw exceeds its captured command buffer");
                        recorder.Indirect(indirectCommands.buffer,offset,groupCount);
                        packetIndex+=groupCount-1;
                    } else recorder.Indexed(batch.count,batch.first,
                        batch.nativeIndirectCount ? batch.nativeTransformIndex:0);
                } else if(batch.particleQuads)recorder.Draw(4,batch.count,0);
                else recorder.Draw(batch.count,1,batch.first);
                ++drawsRecorded;
                previous=packets[packetIndex];
            }
            return drawsRecorded;
        };
        // Decide from actual Vulkan draws after batching. Busy mirror and
        // reflection faces can have hundreds of source packets but only a
        // few native calls; workers would add a join and duplicate binds.
        const bool secondary=generatedRanges[static_cast<std::size_t>(id)].empty() &&
            options.parallelCommandRecording && statistics.availableCpuThreads>1 &&
            targetNativeDraws[static_cast<std::size_t>(id)]>=128;
        const auto contents=secondary ? VK_SUBPASS_CONTENTS_SECONDARY_COMMAND_BUFFERS:VK_SUBPASS_CONTENTS_INLINE;
        VkRenderPassBeginInfo pass{};pass.sType=VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO;
        const bool discardDepth=id>0 && targetDepthCanBeDiscarded[static_cast<std::size_t>(id)];
        pass.renderPass=id==14 ? preserveRenderPass:!id && multisampleRenderPass ? multisampleRenderPass:
            discardDepth ? auxiliaryRenderPass:renderPass;
        const auto sceneFramebuffer=id ? renderedTargets.at(id).framebuffer:framebuffer;
        pass.framebuffer=sceneFramebuffer;
        pass.renderArea={{0,0},{width,height}};pass.clearValueCount=2;pass.pClearValues=clear;
        vkCmdBeginRenderPass(commands,&pass,contents);
        bool copiedFogDepth=false,samplingDepth=false,passActive=true;
        std::uint32_t feedbackGroup{};
        const auto endPass=[&] {
            if(passActive) {vkCmdEndRenderPass(commands);passActive=false;}
        };
        const auto resume=[&] {
            pass.renderPass=samplingDepth ? depthSamplingRenderPass:
                !id && multisampleRenderPass ? resumeMultisampleRenderPass:resumeRenderPass;
            pass.framebuffer=samplingDepth ? depthSamplingFramebuffer:sceneFramebuffer;
            pass.clearValueCount=0;pass.pClearValues=nullptr;
            vkCmdBeginRenderPass(commands,&pass,contents);passActive=true;
        };
        const auto recordSegment=[&](std::size_t firstPacket,std::size_t lastPacket) {
            if(!secondary) {
                auto at=firstPacket;
                for(const auto& generated:generatedRanges[static_cast<std::size_t>(id)]) {
                    if(generated.first<firstPacket || generated.last>lastPacket)continue;
                    if(at<generated.first) {
                        VkDirectDrawRecorder recorder{commands};executedDrawCommands+=recordRange(recorder,at,generated.first);
                    }
                    RecordGeneratedCommands(static_cast<std::size_t>(id),generated);
                    executedDrawCommands+=generated.count;at=generated.last;
                }
                if(at<lastPacket) {
                    VkDirectDrawRecorder recorder{commands};executedDrawCommands+=recordRange(recorder,at,lastPacket);
                }
                recordingThreads.insert(std::this_thread::get_id());
                return;
            }
            const auto packetCount=lastPacket-firstPacket;
            const bool retainCommands=retainFrameDrawCommands;
            constexpr std::size_t packetsPerChunk=512;
            const auto nominalChunks=retainCommands ? 1+(packetCount-1)/packetsPerChunk:
                std::min<std::size_t>(statistics.availableCpuThreads,1+(packetCount-1)/64);
            // A secondary command buffer is a hard draw boundary. Partition
            // at the end of an existing indirect run so workers don't turn
            // one Vulkan draw back into several separate calls.
            std::vector<std::size_t> boundaries{firstPacket};
            boundaries.reserve(nominalChunks+1);
            for(std::size_t index=1;index<nominalChunks;++index) {
                const auto split=firstPacket+(retainCommands ? packetsPerChunk*index:
                    packetCount*index/nominalChunks);
                const auto remaining=packets[split-1]->nativeIndirectCount;
                const auto boundary=remaining>1 ?
                    std::min(lastPacket,split-1+remaining):split;
                if(boundary>boundaries.back() && boundary<lastPacket)boundaries.push_back(boundary);
            }
            boundaries.push_back(lastPacket);
            const auto chunks=boundaries.size()-1;
            auto slots=AcquireRecordingBuffers(chunks);
            std::vector<VkCommandBuffer> buffers;buffers.reserve(chunks);
            for(const auto* slot:slots)buffers.push_back(slot->buffer);
            std::vector<std::uint64_t> drawCounts(chunks);
            std::vector<std::thread::id> threads(chunks);
            std::vector<std::uint8_t> reused(chunks);
            const auto generation=recordingGeneration.load(std::memory_order_relaxed);
            VkCommandBufferInheritanceInfo inheritance{};
            inheritance.sType=VK_STRUCTURE_TYPE_COMMAND_BUFFER_INHERITANCE_INFO;
            inheritance.renderPass=pass.renderPass;inheritance.subpass=0;
            inheritance.framebuffer=pass.framebuffer;
            RunNativeSceneJobs(chunks,[&](std::size_t chunk) {
                auto& slot=*slots[chunk];
                slot.scratch.words.clear();slot.scratch.overflow=false;
                const bool candidate=retainCommands && slot.valid && slot.generation==generation &&
                    slot.pass==inheritance.renderPass && slot.framebuffer==inheritance.framebuffer;
                slot.valid=false;
                if(retainCommands) {
                    VkCaptureDrawRecorder recorder{{slot.buffer},slot.scratch,candidate?&slot.retained:nullptr,inheritance};
                    drawCounts[chunk]=recordRange(recorder,boundaries[chunk],boundaries[chunk+1]);
                    reused[chunk]=recorder.Finish();
                } else {
                    vkRequired(vkResetCommandBuffer(slot.buffer,0),"vkResetCommandBuffer(recording)");
                    VkCommandBufferBeginInfo begin{};begin.sType=VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
                    begin.flags=VK_COMMAND_BUFFER_USAGE_RENDER_PASS_CONTINUE_BIT;begin.pInheritanceInfo=&inheritance;
                    vkRequired(vkBeginCommandBuffer(slot.buffer,&begin),"vkBeginCommandBuffer(recording)");
                    VkDirectDrawRecorder recorder{slot.buffer};
                    drawCounts[chunk]=recordRange(recorder,boundaries[chunk],boundaries[chunk+1]);
                    vkRequired(vkEndCommandBuffer(slot.buffer),"vkEndCommandBuffer(recording)");
                }
                if(!reused[chunk])threads[chunk]=std::this_thread::get_id();
                if(retainCommands && !slot.scratch.overflow) {
                    slot.retained.words.swap(slot.scratch.words);
                    slot.generation=generation;slot.pass=inheritance.renderPass;
                    slot.framebuffer=inheritance.framebuffer;slot.valid=true;
                } else slot.retained.words.clear();
            },2);
            // Completion is synchronous even on an exception: no borrowed
            // packet, descriptor or inheritance data can outlive this scope.
            vkCmdExecuteCommands(commands,static_cast<std::uint32_t>(buffers.size()),buffers.data());
            for(std::size_t index=0;index<chunks;++index) {
                executedDrawCommands+=drawCounts[index];
                if(reused[index])++statistics.reusedCommandBuffers;
                else recordingThreads.insert(threads[index]);
            }
            statistics.commandRecordingChunks+=static_cast<std::uint32_t>(chunks-
                std::count(reused.begin(),reused.end(),std::uint8_t(1)));
        };
        const auto boundary=[&](std::size_t index) {
            const auto& batch=*packets[index];
            return (samplingDepth && index>fogPlan.last) ||
                (batch.feedbackGroup && feedbackGroup!=batch.feedbackGroup) ||
                ((batch.textureFunction==5 || batch.textureFunction==6) && !copiedFogDepth) ||
                batch.textureFunction==8;
        };
        for(std::size_t packetIndex=0;packetIndex<packets.size();) {
            const auto& batch=*packets[packetIndex];
            if(samplingDepth && packetIndex>fogPlan.last) {
                endPass();SetFogDepthReadable(false);samplingDepth=false;
            }
            if(batch.feedbackGroup && feedbackGroup!=batch.feedbackGroup) {
                endPass();CopyFeedback(id);feedbackGroup=batch.feedbackGroup;
            }
            if((batch.textureFunction==5 || batch.textureFunction==6) && !copiedFogDepth) {
                Require(id==0 && fogPlan.present,"Fog depth has no current main attachment");
                endPass();
                if(fogPlan.direct) {SetFogDepthReadable(true);samplingDepth=true;}
                else CopyFogDepth();
                copiedFogDepth=true;
            }
            if(batch.textureFunction==8) {
                Require(id==0 && focusSource.descriptor && focusBlur.color.image,
                    "Focus composite lost its current scratch images");
                endPass();BlurFocus(batch);
            }
            if(!passActive)resume();
            const auto first=packetIndex++;
            while(packetIndex<packets.size() && !boundary(packetIndex))++packetIndex;
            recordSegment(first,packetIndex);
        }
        endPass();
        if(samplingDepth)SetFogDepthReadable(false);
        if(id)Barrier(renderedTargets.at(id).color.image,VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
            VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT,VK_ACCESS_SHADER_READ_BIT,
            VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT,VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT);
    };
    // Preserve packet order within each original target, and satisfy actual
    // image dependencies between targets. Previous-frame sampling is a
    // different image and must never introduce a current-frame feedback loop.
    std::array<std::uint8_t,15> visited{};
    const auto visit=[&](const auto& self,std::int32_t id)->void {
        Require(id>=0 && id<static_cast<std::int32_t>(visited.size()),"Vulkan target graph lost its target range");
        // Target 14 blends its face patches into a persistent image. Its
        // output from this tick is already available to render-only draws.
        if(id==14 && !advanceTemporalImages)return;
        const auto index=static_cast<std::size_t>(id);
        if(visited[index]==2)return;
        Require(visited[index]!=1,"Original render-target graph has a current-frame sampling cycle");
        visited[index]=1;
        for(const auto dependency:targetDependencies[index])self(self,dependency);
        recordPass(id);visited[index]=2;
    };
    for(const auto id:destinations)visit(visit,id);
    // FXAA samples the CURRENT image through the existing history descriptor,
    // so it still needs a same-frame transfer. Ordinary race frames do not.
    // A future frame with a genuine previous-frame reader copies the retained
    // completed color before that frame overwrites it (above).
    if(useSmaa)RenderSmaa();
    if(antialiasing.count) {
        CopyFeedback(0);

        VkRenderPassBeginInfo pass{};pass.sType=VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO;
        pass.renderPass=postProcessRenderPass;pass.framebuffer=postProcessFramebuffer;
        pass.renderArea={{0,0},{options.width,options.height}};
        vkCmdBeginRenderPass(commands,&pass,VK_SUBPASS_CONTENTS_INLINE);
        vkCmdBindPipeline(commands,VK_PIPELINE_BIND_POINT_GRAPHICS,Pipeline(antialiasing));
        vkCmdBindDescriptorSets(commands,VK_PIPELINE_BIND_POINT_GRAPHICS,pipelineLayout,1,1,&frameDescriptor,0,nullptr);

        const VkDeviceSize offset=0;vkCmdBindVertexBuffers(commands,0,1,&vertices.buffer,&offset);
        vkCmdSetViewport(commands,0,1,&antialiasing.viewport);vkCmdSetScissor(commands,0,1,&antialiasing.scissor);

        const float constants[4]{};vkCmdSetBlendConstants(commands,constants);
        const auto descriptor=renderedTargets.at(0).feedbackDescriptor;
        vkCmdBindDescriptorSets(commands,VK_PIPELINE_BIND_POINT_GRAPHICS,pipelineLayout,0,1,&descriptor,0,nullptr);

        VkNativeDrawPush push{};
        push.function=antialiasing.textureFunction;push.test=picture.brightness;
        push.scale=static_cast<float>(picture.contrast)/100.0f;push.minification=picture.gamma;
        vkCmdPushConstants(commands,pipelineLayout,VK_SHADER_STAGE_FRAGMENT_BIT|VK_SHADER_STAGE_VERTEX_BIT,
            0,sizeof(push),&push);

        vkCmdDraw(commands,antialiasing.count,1,antialiasing.first,0);vkCmdEndRenderPass(commands);

    }
    if(advanceTemporalImages)RecordDepthTransfers(nextDepthTransfers,preparedFrame.displayTranslation);
    SubmitRecordedCommands();
    statistics.drawBatches=executedDrawCommands;
    statistics.commandRecordingThreads=static_cast<std::uint32_t>(recordingThreads.size());
    statistics.recordSubmitMilliseconds=std::max(0.0,milliseconds(Clock::now()-renderBegin)-
        statistics.gatherMilliseconds-statistics.fenceWaitMilliseconds);

    const auto journalTicks=platform::TicksNow();
    if(!journalWorkReported || journalTicks-journalWorkTicks>=platform::kTickerFrequency*5u) {
        journalWorkReported=true;journalWorkTicks=journalTicks;
        std::uint64_t mainTriangles=0,mirrorTriangles=0,otherTriangles=0,lineIndices=0;
        std::size_t mainBatches=0,mirrorBatches=0,otherBatches=0;
        for(const auto& batch:batches) {
            auto& count=batch.target==0 ? mainBatches:batch.target==7 ? mirrorBatches:otherBatches;
            ++count;
            if(batch.wireframe)lineIndices+=batch.count;
            else {
                auto& triangles=batch.target==0 ? mainTriangles:batch.target==7 ? mirrorTriangles:otherTriangles;
                triangles+=batch.particleQuads ? 2ull*batch.count:batch.count/3u;
            }
        }
        char detail[1280]{};
        std::snprintf(detail,sizeof(detail),
            "gather=%llu extent=%ux%u samples=%u commands=%zu scene_batches=(%zu,%zu,%zu) "
            "scene_triangles=(%llu,%llu,%llu) line_indices=%llu "
            "transient_vertex_bytes=%llu transient_index_bytes=%llu resident_vertex_upload_bytes=%llu resident_track_uv_upload_bytes=%llu "
            "resident_index_upload_bytes=%llu resident_vertex_slots=%zu texture_keys=%zu resident_textures=%zu pipelines=%zu "
            "available_cpus=%u recording_threads=%u recording_chunks=%u cached_command_buffers=%u native_draw_calls=%llu resident_validation_jobs=%zu "
            "draw_data_staged=%u draw_data_local=%u draw_data_upload_bytes=%llu draw_data_growths=%llu draw_data_allocation_bytes=%llu "
            "pipeline_build_ms=%.3f pipeline_compiler_threads=%u texture_sampler_states=%zu "
            "present_accepted_total=%llu scene_present_total=%llu present_deferred_total=%llu",
            static_cast<unsigned long long>(gatherSerial),options.width,options.height,static_cast<unsigned>(samples),
            preparedFrame.sourceCommands,mainBatches,mirrorBatches,otherBatches,
            static_cast<unsigned long long>(mainTriangles),static_cast<unsigned long long>(mirrorTriangles),
            static_cast<unsigned long long>(otherTriangles),static_cast<unsigned long long>(lineIndices),
            static_cast<unsigned long long>(vertexDataBytes),static_cast<unsigned long long>(indexBytes),
            static_cast<unsigned long long>(residentUploadBytes),static_cast<unsigned long long>(residentTrackUvUploadBytes),static_cast<unsigned long long>(residentIndexUploadBytes),
            residentGeometry.Active().size(),preparedFrame.textureKeys,textures.size(),pipelines.size(),
            statistics.availableCpuThreads,statistics.commandRecordingThreads,statistics.commandRecordingChunks,statistics.reusedCommandBuffers,
            static_cast<unsigned long long>(statistics.drawBatches),residentGeometry.PreparedValidationCount(),
            stagedDrawData?1u:0u,statistics.drawDataDeviceLocal?1u:0u,static_cast<unsigned long long>(statistics.drawDataUploadBytes),
            static_cast<unsigned long long>(statistics.drawDataBufferGrowths),static_cast<unsigned long long>(statistics.drawDataAllocationBytes),
            statistics.pipelineBuildMilliseconds,statistics.pipelineCompilerThreads,textureSamplers.size(),
            static_cast<unsigned long long>(queueStatistics.accepted),static_cast<unsigned long long>(queueStatistics.scenePresents),
            static_cast<unsigned long long>(queueStatistics.deferredPresents));
        platform::RecordSessionEvent("renderer.work",detail);
    }
    residentGeometry.PublishUploads(residentPendingUploads);
    for(const auto slot:residentTrackUvPendingUploads)residentGeometry.Entry(slot).trackUvUploaded=true;
    residentIndexCache.PublishUploads(residentIndexPendingUploads);
    for(const auto slot:residentFixedIndexPendingUploads)residentGeometry.Entry(slot).indicesUploaded=true;
    frame->MarkSubmitted();
    // The source frame no longer owns any pixels referenced by Vulkan: all
    // vertex/index data and texture uploads have been captured into native
    // Vulkan storage before enqueueing the native submit. Releasing strips allows
    // World/Frontend to prepare the next frame while this GPU frame runs.
    // Actual *GPU* buffer/texture retirement is still fence-gated above.
    frame->Complete();
    hasFrame=true;preparedFrame.valid=true;
    preparedFrame.picture={{picture.brightness,picture.contrast,picture.gamma}};

    for(auto& entry:renderedTargets)entry.second.initialized=true;
    // Successful QueueSubmit publishes captured image content for the next
    // CPU frame. Actual reuse/replacement still waits for its GPU fence.
    // A Gather/recording failure leaves new entries invalid for a retry.
    for(auto& texture:textures)texture.uploadCompleted=true;

    // Bound retained CPU keys across all passes/lanes. Executable Vulkan
    // buffers own their recorded values; releasing a comparison key cannot
    // affect this submission. The next use simply records that slot again.
    std::size_t retainedWords=0;
    for(auto& lane:recordingLanes)for(auto& slot:lane.buffers) {
        const auto words=slot.retained.words.capacity()+slot.scratch.words.capacity();
        if(retainedWords+words<=8u*1024u*1024u/sizeof(std::uint64_t))retainedWords+=words;
        else {slot.valid=false;slot.retained=VkDrawProgram{};slot.scratch=VkDrawProgram{};}
    }
    CollectQueueResults();
    return true;
}

EcstasyVulkanColorReadback EcstasyVulkanDevice::Storage::ReadColorTarget(std::int32_t targetId)
{
    // This diagnostic temporarily uses the queue directly after its sole
    // asynchronous owner has drained. No producer can enqueue concurrently.
    DrainQueue();
    Require(hasFrame && (targetId==0 || (targetId>=7 && targetId<=14)),
        "Colour readback requires a completed native render target");
    const auto found=renderedTargets.find(targetId);
    Require(found!=renderedTargets.end() && found->second.initialized,
        "Colour readback target has not been rendered");
    const auto& target=found->second;
    EcstasyVulkanColorReadback output;output.width=target.width;output.height=target.height;
    const VkDeviceSize byteCount=VkDeviceSize(output.width)*output.height*4u;
    Require(byteCount && byteCount<=std::numeric_limits<std::size_t>::max(),
        "Colour readback exceeds host address space");
    output.rgba.resize(static_cast<std::size_t>(byteCount));
    // This diagnostic is deliberately separate from Render and its fence,
    // timestamps, depth readback requests and queue-presentation accounting.
    // It has no allocations, copies or waits in a normal gameplay frame.
    vkRequired(vkWaitForFences(device,1,&fence,VK_TRUE,UINT64_MAX),"vkWaitForFences(colour capture)");
    const auto source=targetId ? target.color.image:color.image;
    Require(source!=VK_NULL_HANDLE,"Colour readback lost its actual image");
    const auto retainedLayout=targetId ? VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL:VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
    VkNativeBuffer staging;
    VkCommandBuffer copyCommands{};
    VkFence copyFence{};
    bool submitted{};
    const auto close=[&]() noexcept {
        if(submitted)(void)vkWaitForFences(device,1,&copyFence,VK_TRUE,UINT64_MAX);
        if(copyFence)vkDestroyFence(device,copyFence,nullptr);
        if(copyCommands)vkFreeCommandBuffers(device,commandPool,1,&copyCommands);
        Destroy(staging);
    };
    try {
        CreateBuffer(staging,byteCount,VK_BUFFER_USAGE_TRANSFER_DST_BIT,
            VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT|VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,true);
        VkCommandBufferAllocateInfo allocate{};allocate.sType=VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
        allocate.commandPool=commandPool;allocate.level=VK_COMMAND_BUFFER_LEVEL_PRIMARY;allocate.commandBufferCount=1;
        vkRequired(vkAllocateCommandBuffers(device,&allocate,&copyCommands),"vkAllocateCommandBuffers(colour capture)");
        VkFenceCreateInfo createFence{};createFence.sType=VK_STRUCTURE_TYPE_FENCE_CREATE_INFO;
        vkRequired(vkCreateFence(device,&createFence,nullptr,&copyFence),"vkCreateFence(colour capture)");
        VkCommandBufferBeginInfo begin{};begin.sType=VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
        begin.flags=VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
        vkRequired(vkBeginCommandBuffer(copyCommands,&begin),"vkBeginCommandBuffer(colour capture)");
        VkImageMemoryBarrier imageBarrier{};imageBarrier.sType=VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
        imageBarrier.srcAccessMask=VK_ACCESS_MEMORY_WRITE_BIT|VK_ACCESS_MEMORY_READ_BIT;
        imageBarrier.dstAccessMask=VK_ACCESS_TRANSFER_READ_BIT;
        imageBarrier.oldLayout=retainedLayout;imageBarrier.newLayout=VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
        imageBarrier.srcQueueFamilyIndex=imageBarrier.dstQueueFamilyIndex=VK_QUEUE_FAMILY_IGNORED;
        imageBarrier.image=source;imageBarrier.subresourceRange={VK_IMAGE_ASPECT_COLOR_BIT,0,1,0,1};
        vkCmdPipelineBarrier(copyCommands,VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,VK_PIPELINE_STAGE_TRANSFER_BIT,
            0,0,nullptr,0,nullptr,1,&imageBarrier);
        VkBufferImageCopy copy{};copy.imageSubresource={VK_IMAGE_ASPECT_COLOR_BIT,0,0,1};
        copy.imageExtent={output.width,output.height,1};
        vkCmdCopyImageToBuffer(copyCommands,source,VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,staging.buffer,1,&copy);
        imageBarrier.srcAccessMask=VK_ACCESS_TRANSFER_READ_BIT;
        imageBarrier.dstAccessMask=targetId ? VK_ACCESS_SHADER_READ_BIT:VK_ACCESS_TRANSFER_READ_BIT;
        imageBarrier.oldLayout=VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;imageBarrier.newLayout=retainedLayout;
        VkBufferMemoryBarrier hostBarrier{};hostBarrier.sType=VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER;
        hostBarrier.srcAccessMask=VK_ACCESS_TRANSFER_WRITE_BIT;hostBarrier.dstAccessMask=VK_ACCESS_HOST_READ_BIT;
        hostBarrier.srcQueueFamilyIndex=hostBarrier.dstQueueFamilyIndex=VK_QUEUE_FAMILY_IGNORED;
        hostBarrier.buffer=staging.buffer;hostBarrier.size=byteCount;
        vkCmdPipelineBarrier(copyCommands,VK_PIPELINE_STAGE_TRANSFER_BIT,
            VK_PIPELINE_STAGE_HOST_BIT|(targetId ? VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT:VK_PIPELINE_STAGE_TRANSFER_BIT),
            0,0,nullptr,1,&hostBarrier,1,&imageBarrier);
        vkRequired(vkEndCommandBuffer(copyCommands),"vkEndCommandBuffer(colour capture)");
        VkSubmitInfo submit{};submit.sType=VK_STRUCTURE_TYPE_SUBMIT_INFO;
        submit.commandBufferCount=1;submit.pCommandBuffers=&copyCommands;
        vkRequired(vkQueueSubmit(queue,1,&submit,copyFence),"vkQueueSubmit(colour capture)");submitted=true;
        vkRequired(vkWaitForFences(device,1,&copyFence,VK_TRUE,UINT64_MAX),"vkWaitForFences(colour copy)");
        submitted=false;
        std::memcpy(output.rgba.data(),staging.mapped,output.rgba.size());
    }catch(...) {close();throw;}
    close();return output;
}


EcstasyVulkanDevice::EcstasyVulkanDevice(const EcstasyVulkanOptions& options):storage_(std::make_unique<Storage>(options)){}
EcstasyVulkanDevice::~EcstasyVulkanDevice()=default;
void EcstasyVulkanDevice::Render(EcstasyFrame& frame)
{
    try {(void)storage_->Render(&frame);}
    catch(const std::exception& error) {
        platform::RecordSessionEvent("renderer.frame.failed",error.what());throw;
    } catch(...) {
        platform::RecordSessionEvent("renderer.frame.failed","Unknown native renderer failure");throw;
    }
}
bool EcstasyVulkanDevice::CanRenderPrepared() const noexcept
{
    return storage_->CanRenderPrepared();
}
bool EcstasyVulkanDevice::RenderPrepared()
{
    try {return storage_->Render(nullptr);}
    catch(const std::exception& error) {
        storage_->InvalidatePrepared();
        platform::RecordSessionEvent("renderer.frame.failed",error.what());throw;
    } catch(...) {
        storage_->InvalidatePrepared();
        platform::RecordSessionEvent("renderer.frame.failed","Unknown native renderer failure");throw;
    }
}
void EcstasyVulkanDevice::InvalidatePrepared() noexcept
{
    storage_->InvalidatePrepared();
}
void EcstasyVulkanDevice::CollectCompletedSunDepth()
{
    auto& s=*storage_;
    s.RefreshQueueState();
    if(s.depthReadbacks.empty() || !s.nativeSubmissionPending)return;
    if(!s.queueDispatch->WasSubmitted(s.sceneSubmission))return;
    const auto status=vkGetFenceStatus(s.device,s.fence);
    if(status==VK_NOT_READY)return;
    vkRequired(status,"vkGetFenceStatus(sun depth)");
    s.PublishDepthTransfers();
}
void EcstasyVulkanDevice::Resize(std::uint32_t width,std::uint32_t height)
{
    Require(width && height,"Cannot resize a Vulkan target to zero");auto& s=*storage_;
    if(width==s.options.width && height==s.options.height)return;
    s.DrainQueue();
    vkRequired(vkDeviceWaitIdle(s.device),"vkDeviceWaitIdle(resize)");s.CloseTargets();s.queueNeedsRecreation=false;
    s.options.width=width;s.options.height=height;s.CreateTargets();
}
void EcstasyVulkanDevice::ConfigurePresentation(bool vsync)
{
    auto& s=*storage_;if(s.options.vsync==vsync)return;
    s.DrainQueue();
    vkRequired(vkDeviceWaitIdle(s.device),"vkDeviceWaitIdle(presentation settings)");
    s.CloseTargets();s.queueNeedsRecreation=false;s.options.vsync=vsync;s.CreateTargets();
}
void EcstasyVulkanDevice::SetLogicalSize(std::uint32_t width,std::uint32_t height)
{
    Require(width && height,"Logical Vulkan viewport dimensions are zero");
    if(width!=storage_->options.logicalWidth || height!=storage_->options.logicalHeight)
        storage_->InvalidatePrepared();
    storage_->options.logicalWidth=width;storage_->options.logicalHeight=height;
}
void EcstasyVulkanDevice::SetPresentationActive(bool active) noexcept
{
    if(storage_->queueDispatch)storage_->queueDispatch->SetPresentationActive(active);
}
std::uint32_t EcstasyVulkanDevice::Width() const noexcept{return storage_->options.width;}
std::uint32_t EcstasyVulkanDevice::Height() const noexcept{return storage_->options.height;}
const EcstasyVulkanFrameStatistics& EcstasyVulkanDevice::LastFrameStatistics() const noexcept{return storage_->statistics;}
EcstasyVulkanColorReadback EcstasyVulkanDevice::ReadColorTarget(std::int32_t target)
{
    return storage_->ReadColorTarget(target);
}
}
#endif // HP2_ENABLE_VULKAN

/* Individually qualified coordinator and cinematic view owners. */
int32_t carViewCrossesNearPlane(const CarCinematicView* view,CarMovement* movement,
    uint16_t projectionAngle)
{
    float localToWorld[16],combined[16],minimum[4],maximum[4];
    const VehicleState* state=movement->bindings.state;
    memcpy(localToWorld,state->orientation,sizeof(localToWorld));
    memcpy(localToWorld+12,state->position,3*sizeof(float));localToWorld[15]=1.0f;
    vectorMatrixMultiply(combined,view->current.matrix,localToWorld);
    DriverPhysicsVehicle physics{};physics.movement=movement;
    driverCollisionBounds(&physics,minimum,maximum);
    const uint16_t referenceHalf=(uint16_t)(projectionAngle>>1);
    const float referenceTangent=finiteRatio(rotationSineAngle(referenceHalf),vectorCosineAngle(referenceHalf));
    const uint16_t viewHalf=(uint16_t)(view->current.fieldOfView>>1);
    const float viewTangent=finiteRatio(rotationSineAngle(viewHalf),vectorCosineAngle(viewHalf));
    const float plane=finiteRatio(view->current.nearClip*referenceTangent,viewTangent);
    float previous=0.0f;
    for (int corner=0;corner<8;++corner) {
        const float point[4]={corner&4?maximum[0]:minimum[0],corner&2?maximum[1]:minimum[1],
            corner&1?maximum[2]:minimum[2],0};
        float transformed[4];vectorMatrixTransformPoint(transformed,combined,point);
        const float distance=transformed[2]-plane;
        if (corner>0 && distance*previous<0.0f) return 1;
        previous=distance;
    }
    return 0;
}
