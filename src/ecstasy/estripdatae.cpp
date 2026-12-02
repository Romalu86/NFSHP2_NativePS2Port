// Native PC adaptation of the corresponding original rendering boundary.
#include "inc/EcstasyE.hpp"
#include "bware/inc/bChunk.hpp"
#include "indep/inc/FlailerChunks.hpp"
#ifdef HP2_ENABLE_VULKAN
namespace hp2 {
void EcstasyVulkanDevice::Storage::Gather(const EcstasyFrame& frame,
    std::vector<VkVertex>& output,std::vector<std::uint32_t>& elementIndices,
    std::vector<VkDrawBatch>& batches)
{
    // BeginGather also identifies validation performed during overlap
    // preflight. The sealed frame cannot mutate between that check and here.
    residentGeometry.Begin(gatherSerial);residentIndexCache.Begin(gatherSerial);
    residentFrameVertices=0;residentFrameIndices=0;gatheredResidentIndexSpans.clear();
    nativeStripJobs.clear();nativeWorkRanges.clear();nativeFrameShading.Clear();gatheredTrackUv.clear();
    const auto nativeWorkers=NativeSceneEffectiveHardwareConcurrency();
    residentGeometry.ValidateSources(frame.Commands(),nativeWorkers);
    const bool directSourcePreparation=nativeWorkers<=1;
    std::size_t nativePendingWork=0;
    // Cold raw uploads use the shared native pool after ordered state
    // capture. Warm source validation above needs no vertex repacking.
    // There is no private renderer thread pool and no CPU vertex shader.
    if(!directSourcePreparation)nativeStripJobs.reserve(frame.Commands().size());

    std::array<float,2> textureLod{},lastDepthRange{};
    std::array<float,5> lastDepthProjection{};bool depthRangeValid=false;
    std::uint32_t glyphBoundsIndex{};
    auto appendValidated=[&](const VkVertex& vertex) {
        Require(output.size()<std::numeric_limits<std::uint32_t>::max(),
            "Vulkan frame vertex count exceeds32-bit index range");
        const auto index=static_cast<std::uint32_t>(output.size());
        output.push_back(vertex);output.back().lod=textureLod;output.back().glyphBoundsIndex=glyphBoundsIndex;
        return index;
    };
    auto append=[&](const VkVertex& vertex) {
        // Validate every component before publishing a vertex. Construct
        // diagnostics only on failure; Require's std::string parameter
        // otherwise allocates eleven temporary strings per emitted vertex.
        for(auto value:vertex.position)if(!std::isfinite(value))throw std::runtime_error("Nonfinite original vertex position");
        for(auto value:vertex.uvq)if(!std::isfinite(value))throw std::runtime_error("Nonfinite original texture coordinate");
        for(auto value:vertex.color)if(!std::isfinite(value))throw std::runtime_error("Nonfinite original vertex color");
        return appendValidated(vertex);
    };
    // A sealed frame borrows one stable texture identity/descriptor per
    // source. Validate through the normal upload path on its first use for
    // each clamp context; repeated strips then need no associative lookup.
    // This scratch cache never crosses Gather, owns no resource and keeps
    // separate clamp/repeat indices for authored NPOT textures. Indices stay
    // valid when the texture vector grows; retirement happens before Gather.
    struct FrameTextureResolution {
        const TextureInfo* source{};
        std::array<std::size_t,2> indices{};
        std::uint8_t contexts{};
    };
    std::array<FrameTextureResolution,256> frameTextures{};
    const auto resolveTexture=[&](const TextureInfo& texture,bool forcedClamp) {
        const auto identity=reinterpret_cast<std::uintptr_t>(&texture);
        const auto slot=((identity>>4)^(identity>>12)^(identity>>20))&(frameTextures.size()-1);
        auto& resolved=frameTextures[slot];
        const auto context=static_cast<std::size_t>(forcedClamp);
        const auto mask=static_cast<std::uint8_t>(1u<<context);
        if(resolved.source==&texture && (resolved.contexts&mask))return resolved.indices[context];
        const auto key=NativeTextureKey(texture,forcedClamp);
        auto found=textureIndices.find(key);
        if(found==textureIndices.end()) {
            const auto index=textures.size();textures.emplace_back();
            found=textureIndices.emplace(key,index).first;
            UploadTexture(texture,index,key.repeatedPadding);textures[index].validatedGather=gatherSerial;
        } else if(textures[found->second].validatedGather!=gatherSerial) {
            const auto index=found->second;
            ++statistics.textureValidations;
            if(!textures[index].Matches(texture))UploadTexture(texture,index,key.repeatedPadding);
            textures[index].validatedGather=gatherSerial;
        }
        if(resolved.source!=&texture) {resolved.source=&texture;resolved.contexts=0;}
        resolved.indices[context]=found->second;resolved.contexts|=mask;
        return found->second;
    };
    struct FrameViewport {
        const EcstasyRenderTarget* target{};
        VkViewport viewport{},unclipped{};
        VkRect2D scissor{};
        std::array<double,2> clipScale{{1.0,1.0}},clipOffset{};
    };
    // View dimensions and display calibration are fixed for this Gather.
    // Depth projection still depends on the material's projection selector.
    std::array<std::array<FrameViewport,static_cast<std::size_t>(EcstasyUiPlacement::FitImage)+1>,
        15> frameViewports{};
    const auto resolveViewport=[&](const EcstasyRenderTarget& target,std::int32_t destination,
        EcstasyUiPlacement placement,std::uint32_t outputWidth,std::uint32_t outputHeight,
        const std::array<double,2>& translation) -> const FrameViewport& {
        auto& raster=frameViewports[static_cast<std::size_t>(target.id)][static_cast<std::size_t>(placement)];
        if(raster.target==&target)return raster;
        raster=FrameViewport{};raster.target=&target;
        const float width=static_cast<float>(target.width),height=static_cast<float>(target.height);
        const float sx=destination ? static_cast<float>(outputWidth)/width :
            static_cast<float>(options.width)/static_cast<float>(options.logicalWidth);
        const float sy=destination ? static_cast<float>(outputHeight)/height :
            static_cast<float>(options.height)/static_cast<float>(options.logicalHeight);
        const auto fitted=ecstasyNativeUiViewport(placement,
            {static_cast<float>(target.left),static_cast<float>(target.top),width,height});
        raster.viewport={fitted[0]*sx,fitted[1]*sy,fitted[2]*sx,fitted[3]*sy,0.0f,1.0f};
        raster.unclipped=raster.viewport;
        if(translation[0]!=0.0 || translation[1]!=0.0) {
            // Crop before converting to Vulkan integers. The homogeneous
            // adjustment maps pixels to the same translated positions.
            const double x=static_cast<double>(raster.viewport.x)+translation[0]*outputWidth;
            const double y=static_cast<double>(raster.viewport.y)+translation[1]*outputHeight;
            const double w=raster.viewport.width,h=raster.viewport.height;
            const double left=std::clamp(x,0.0,static_cast<double>(outputWidth));
            const double top=std::clamp(y,0.0,static_cast<double>(outputHeight));
            const double right=std::clamp(x+w,0.0,static_cast<double>(outputWidth));
            const double bottom=std::clamp(y+h,0.0,static_cast<double>(outputHeight));
            if(right<=left || bottom<=top)return raster;
            const double croppedWidth=right-left,croppedHeight=bottom-top;
            raster.clipScale={{w/croppedWidth,h/croppedHeight}};
            raster.clipOffset={{(2.0*(x-left)+w-croppedWidth)/croppedWidth,
                (2.0*(y-top)+h-croppedHeight)/croppedHeight}};
            raster.viewport={static_cast<float>(left),static_cast<float>(top),
                static_cast<float>(croppedWidth),static_cast<float>(croppedHeight),0.0f,1.0f};
            const auto l=static_cast<std::int32_t>(std::floor(left));
            const auto t=static_cast<std::int32_t>(std::floor(top));
            const auto r=static_cast<std::int32_t>(std::ceil(right));
            const auto b=static_cast<std::int32_t>(std::ceil(bottom));
            raster.scissor={{l,t},{static_cast<std::uint32_t>(r-l),static_cast<std::uint32_t>(b-t)}};
        } else {
            const auto& vp=raster.viewport;
            const auto left=std::clamp(static_cast<std::int32_t>(vp.x),0,static_cast<std::int32_t>(outputWidth));
            const auto top=std::clamp(static_cast<std::int32_t>(vp.y),0,static_cast<std::int32_t>(outputHeight));
            const auto right=std::clamp(static_cast<std::int32_t>(vp.x+vp.width),left,static_cast<std::int32_t>(outputWidth));
            const auto bottom=std::clamp(static_cast<std::int32_t>(vp.y+vp.height),top,static_cast<std::int32_t>(outputHeight));
            raster.scissor={{left,top},{static_cast<std::uint32_t>(right-left),static_cast<std::uint32_t>(bottom-top)}};
        }
        return raster;
    };
    for (const auto& draw:frame.Commands()) {
        if(draw.kind==EcstasyDrawKind::SourceViewportClear) {
            Require(frame.InGamePresentation() && draw.view && draw.view->id>0 && draw.view->id<4 &&
                draw.target && draw.target->id>=0 && draw.target->id<15 &&
                !draw.texture && !draw.strip && !draw.model,"Source viewport clear acquired a foreign resource owner");
            VkDrawBatch clear;clear.sourceViewportClear=true;
            clear.depth=clear.depthWrite=true;
            clear.target=draw.target->id>=7?draw.target->id:0;
            const auto outputWidth=clear.target?renderedTargets.at(clear.target).width:options.width;
            const auto outputHeight=clear.target?renderedTargets.at(clear.target).height:options.height;
            const auto translation=clear.target?std::array<double,2>{}:frame.DisplayTranslation();
            const auto& raster=resolveViewport(*draw.target,clear.target,EcstasyUiPlacement::OriginalCanvas,
                outputWidth,outputHeight,translation);
            clear.viewport=raster.viewport;clear.scissor=raster.scissor;
            if(clear.scissor.extent.width && clear.scissor.extent.height)batches.push_back(clear);
            continue;
        }
        if(draw.kind==EcstasyDrawKind::BlackAndWhitePass || draw.kind==EcstasyDrawKind::DestinationFilterPass) {
            Require(draw.target && draw.target->id>=0 && draw.target->id<7 && draw.feedbackGroup,
                "Colour feedback lost its original view or source-stage group");
            const auto region=ecstasyNativeFeedbackRegion(*draw.target,options.width,options.height,
                options.logicalWidth,options.logicalHeight,frame.DisplayTranslation());
            if(!region.scissor[2] || !region.scissor[3])continue;
            VkDrawBatch feedback;feedback.target=0;feedback.feedbackGroup=draw.feedbackGroup;
            feedback.textureFunction=draw.kind==EcstasyDrawKind::BlackAndWhitePass ? 9:10;
            feedback.blend=0x00000202u; // source overwrite; RGB equation is evaluated by the shader.
            feedback.viewport={region.viewport[0],region.viewport[1],region.viewport[2],region.viewport[3],0,1};
            feedback.scissor={{region.scissor[0],region.scissor[1]},
                {static_cast<std::uint32_t>(region.scissor[2]),static_cast<std::uint32_t>(region.scissor[3])}};
            std::array<float,4> tint{{1,1,1,1}};
            std::array<float,2> sourceLod{};
            if(feedback.textureFunction==10) {
                Require(draw.texture && draw.screenFilter.textureFunction==0 &&
                    draw.screenFilter.blend==std::array<std::uint8_t,4>{{1,0,2,1}},
                    "Destination filter lost its released TFX/ALPHA inputs");
                feedback.texture=resolveTexture(*draw.texture,false);
                feedback.lodScale=static_cast<float>(draw.screenFilter.fixedAlpha)/128.0f;
                const auto* wire=draw.texture->descriptor->authoredRecord;
                feedback.minification=options.textureFilter==EcstasyTextureFilter::Authored ? wire[0x70]:-2;
                std::int32_t mipK=ReadU16(wire+0x72)&0xfff;if(mipK&0x800)mipK-=0x1000;
                sourceLod={{static_cast<float>(1u<<wire[0x71]),static_cast<float>(mipK)*0.0625f}};
                for(std::size_t lane=0;lane<4;++lane)tint[lane]=static_cast<float>(draw.screenFilter.color[lane])/128.0f;
            }
            feedback.first=static_cast<std::uint32_t>(output.size());feedback.count=3;
            const auto& uv=region.textureRectangle;
            output.push_back({{{-1,-1,0,1}},{{uv[0],uv[1],1}},tint,sourceLod});
            output.push_back({{{3,-1,0,1}},{{uv[0]+2*(uv[2]-uv[0]),uv[1],1}},tint,sourceLod});
            output.push_back({{{-1,3,0,1}},{{uv[0],uv[1]+2*(uv[3]-uv[1]),1}},tint,sourceLod});
            batches.push_back(feedback);continue;
        }
        if(draw.kind==EcstasyDrawKind::FogPass || draw.kind==EcstasyDrawKind::FocusMaskPass) {
            Require(draw.depthPalette && draw.target && draw.target->id>=0 && draw.target->id<7 &&
                draw.target->width>0 && draw.target->height>0,"Fog packet lost its source view/palette");
            VkDrawBatch fog;fog.target=0;fog.textureFunction=draw.kind==EcstasyDrawKind::FogPass ? 5:6;
            fog.depth=fog.depthWrite=false;
            fog.blend=draw.depthPalette->blend;fog.blendConstant=draw.depthPalette->blendConstant;
            fog.minification=static_cast<std::int32_t>(DepthPalette(*draw.depthPalette));
            fog.lodScale=draw.target->format==0x31 ? 16777215.0f:65535.0f;
            if(frame.SourceDepthDirect())fog.lodScale=-fog.lodScale;
            const double sx=static_cast<double>(options.width)/options.logicalWidth;
            const double sy=static_cast<double>(options.height)/options.logicalHeight;
            const auto translation=frame.DisplayTranslation();
            const double x=draw.target->left*sx+translation[0]*options.width;
            const double y=draw.target->top*sy+translation[1]*options.height;
            const double left=std::clamp(x,0.0,static_cast<double>(options.width));
            const double top=std::clamp(y,0.0,static_cast<double>(options.height));
            const double right=std::clamp(x+draw.target->width*sx,0.0,static_cast<double>(options.width));
            const double bottom=std::clamp(y+draw.target->height*sy,0.0,static_cast<double>(options.height));
            if(right<=left || bottom<=top)continue;
            fog.viewport={static_cast<float>(left),static_cast<float>(top),static_cast<float>(right-left),static_cast<float>(bottom-top),0,1};
            const auto l=static_cast<std::int32_t>(std::floor(left)),t=static_cast<std::int32_t>(std::floor(top));
            fog.scissor={{l,t},{static_cast<std::uint32_t>(std::ceil(right)-l),static_cast<std::uint32_t>(std::ceil(bottom)-t)}};
            fog.first=static_cast<std::uint32_t>(output.size());fog.count=3;
            output.push_back({{{-1,-1,0,1}},{{0,0,1}},{{1,1,1,1}}});
            output.push_back({{{3,-1,0,1}},{{0,0,1}},{{1,1,1,1}}});
            output.push_back({{{-1,3,0,1}},{{0,0,1}},{{1,1,1,1}}});
            batches.push_back(fog);continue;
        }
        if(draw.kind==EcstasyDrawKind::DepthOfFieldPass) {
            Require(draw.focus && draw.target && draw.target->id>=0 && draw.target->id<7 &&
                frame.SourceDisplayExtent()[0] && frame.SourceDisplayExtent()[1],
                "Depth of field lost its source display/settings");
            const auto& focus=*draw.focus;
            // Complete48-byte JitterOffsets PAL2DA750, independently
            // matched to Beta2D1D20. Adjacent bytes belong to FogPalette.
            static constexpr float jitter[6][2]={{0,0},{2,2},{2,0},{2,2},{0,2},{0,0}};
            Require(focus.numPasses>=0 && focus.numPasses<=6,"Focus tap count exceeds its original JitterOffsets table");
            const auto& extent=frame.SourceDisplayExtent();
            VkDrawBatch composite;composite.target=0;composite.textureFunction=8;
            composite.blend=draw.rasterState[0];composite.blendConstant=static_cast<float>(focus.compositeBlend[4])/128.0f;
            composite.viewport={0,0,static_cast<float>(options.width),static_cast<float>(options.height),0,1};
            composite.scissor={{0,0},{options.width,options.height}};
            composite.focusFirst=static_cast<std::uint32_t>(output.size());
            composite.focusPassCount=focus.numPasses;composite.focusBlend=static_cast<float>(focus.jitterBlend)/128.0f;
            const auto triangle=[&](float u,float v) {
                output.push_back({{{-1,-1,0,1}},{{u,v,1}},{{1,1,1,1}}});
                output.push_back({{{3,-1,0,1}},{{u+2,v,1}},{{1,1,1,1}}});
                output.push_back({{{-1,3,0,1}},{{u,v+2,1}},{{1,1,1,1}}});
            };
            for(std::int32_t index=0;index<focus.numPasses;++index)
                // GS window centers are integers; texture centers n+.5.
                // Half-size XY0/UV0 therefore samples source2*j, whereas
                // a native full-rectangle draw samples2*j+1. Keep this
                // one-source-pixel phase in the selected PC raster scale.
                triangle((jitter[index][0]-1.0f)/extent[0],(jitter[index][1]-1.0f)/extent[1]);
            composite.first=static_cast<std::uint32_t>(output.size());composite.count=3;
            // Native source-pixel displacement; the default full rectangle
            // has zero displacement. The earlier half-size tap phase is
            // independent and remains part of the filter's sampling pattern.
            Require(std::isfinite(focus.compositeOffsetPixels[0]) && std::isfinite(focus.compositeOffsetPixels[1]),
                "Focus composite displacement is not finite");
            triangle(focus.compositeOffsetPixels[0]/static_cast<float>(extent[0]),
                focus.compositeOffsetPixels[1]/static_cast<float>(extent[1]));
            batches.push_back(composite);continue;
        }
        glyphBoundsIndex=0;
        if(draw.kind==EcstasyDrawKind::FlailerPolygon && draw.polygon) {
            const auto& bounds=draw.polygon->glyphSamplingBounds;
            if(bounds[2]>0.0f && bounds[3]>0.0f) {
                Require(std::all_of(bounds.begin(),bounds.end(),[](float v){return std::isfinite(v);}) &&
                    bounds[0]>0 && bounds[1]>0 && bounds[2]>=bounds[0] && bounds[3]>=bounds[1] &&
                    bounds[2]<=1.0f && bounds[3]<=1.0f,"Glyph sampling bounds exceed their actual atlas cell");
                Require(gatheredGlyphBounds.size()<std::numeric_limits<std::uint32_t>::max(),"Glyph sampling table exceeds native range");
                glyphBoundsIndex=static_cast<std::uint32_t>(gatheredGlyphBounds.size());
                gatheredGlyphBounds.push_back(bounds);
            }
        }
        const bool untexturedTrack=NativeUntexturedPcGouraud(draw);
        const bool targetSample=draw.sampledTarget!=nullptr;
        const bool rearSample=draw.kind==EcstasyDrawKind::RenderTargetPolygon;
        const bool remap=draw.kind==EcstasyDrawKind::RenderTargetStrip;
        const bool reflection=draw.kind==EcstasyDrawKind::SolidReflectionStrip;
        const bool specular=draw.kind==EcstasyDrawKind::SolidSpecularStrip;
        const bool filter=draw.kind==EcstasyDrawKind::ScreenFilterPolygon;
        const bool screenPolygon=draw.kind==EcstasyDrawKind::ScreenPolygon;
        Require(draw.target && draw.target->id>=0 && draw.target->id<=14 && draw.target->width>0 && draw.target->height>0 &&
            (targetSample || untexturedTrack ? !draw.texture:draw.texture!=nullptr),"Vulkan draw lost its actual image or render target");
        const auto destination=draw.target->id>=7 ? draw.target->id:0;
        const auto sampled=targetSample ? (draw.sampledTarget->id>=7 ? draw.sampledTarget->id:0):-1;
        if(targetSample) {
            const auto& owner=renderedTargets.at(sampled);
            Require((draw.sampledPreviousFrame ? owner.previousDescriptor:owner.descriptor)!=VK_NULL_HANDLE,
                "Vulkan target draw lost its current/previous image owner");
            Require(draw.sampledPreviousFrame || sampled!=destination,
                "A render target cannot sample its own current attachment");
        }
        const std::uint8_t* wire=nullptr;std::size_t textureIndex{};
        if(untexturedTrack)textureIndex=UnusedTrackTextureBinding();
        else if(!targetSample) {
            textureIndex=resolveTexture(*draw.texture,NativeDrawClampsTexture(draw));wire=draw.texture->descriptor->authoredRecord;
        }
        const bool particle=draw.kind==EcstasyDrawKind::ParticleGroup;
        const bool mirrorOverlay=draw.kind==EcstasyDrawKind::MirrorOverlayPolygon;
        const bool ui=draw.kind==EcstasyDrawKind::FlailerPolygon || rearSample || mirrorOverlay || filter || remap || screenPolygon;
        const bool layeredUi=ui && (draw.rasterState[2]&255u)!=0;
        Require(elementIndices.size()<=std::numeric_limits<std::uint32_t>::max(),
            "Vulkan frame index count exceeds32-bit draw range");
        VkDrawBatch batch;batch.indexed=true;batch.sourceDepthDirect=frame.SourceDepthDirect();
        batch.first=static_cast<std::uint32_t>(elementIndices.size());batch.texture=textureIndex;
        // AttachMicroCode's TME/primitive controls feed the solid VU
        // templates; UI and immediate particle packets have independent PRIM.
        const bool solidPrimitive=draw.kind==EcstasyDrawKind::SolidStrip || reflection || specular;
        // The showcase Gouraud color is linear in screen space. STQ still
        // follows the shader's independent texture-coordinate interpolation.
        batch.screenLinearColor=solidPrimitive && frame.ApplicationState()==3;
        if(draw.lightMaterial && draw.lightMaterial->nativePcPaint)batch.screenLinearColor=false;
        batch.wireframe=solidPrimitive && (draw.nativeRenderEggState&EcstasyRenderEggWireframe)!=0;
        batch.untextured=solidPrimitive && (draw.nativeRenderEggState&EcstasyRenderEggTexturing)==0;
        batch.showcaseEnvironmentBlend=reflection && draw.showcaseEnvironmentBlend && !batch.untextured;
        batch.pcGlassMask=draw.pcGlassMask;
        // CreateTextureContext108F98 consumes the clamp override for the
        // actual authored texture. Native image/history passes own samplers.
        batch.clampTopLeft=NativeDrawClampsTexture(draw);
        batch.target=destination;batch.sampledTarget=sampled;batch.sampledPreviousFrame=draw.sampledPreviousFrame;
        batch.depth=(!ui || layeredUi || rearSample || mirrorOverlay || filter || screenPolygon);
        std::int32_t mipK=0;
        if(!untexturedTrack) {
        batch.depthWrite=targetSample || filter ? draw.zWriteEnabled:
            layeredUi ? draw.zWriteEnabled && wire[0x50]!=0:!ui && draw.zWriteEnabled && !draw.depthSorted;
        if(reflection || specular || remap)batch.depthWrite=false;
        batch.blend=draw.rasterState[0];batch.blendConstant=static_cast<float>(draw.rasterState[1]&255u)/128.0f;
        batch.textureFunction=targetSample || reflection ? 0:wire[0x4e];
        if(reflection && draw.lightMaterial->nativePcPaint)
            batch.textureFunction=draw.lightMaterial->nativePcPaint>=3?14:
                draw.lightMaterial->nativeDomain==EditorMarkerLightMaterialDomain::InGame?12:15;
        batch.alphaTest=rearSample ? ecstasyNativeMirrorCompositeAlphaTest() :
            targetSample || reflection || specular || filter ? 0:draw.texture->requiresDepthSort ? 1:0;
        batch.minification=targetSample ? 2:wire[0x70];
        // UI coordinates are authored in640x480 and scaled by the PC
        // output extent. Keep their atlas sampling linear at level0; the
        // selectable world filter must not pixelate fonts or movie panels.
        if(draw.kind==EcstasyDrawKind::FlailerPolygon)batch.minification=-1;
        else if(options.textureFilter!=EcstasyTextureFilter::Authored)batch.minification=-2;
        batch.lodScale=targetSample ? 1.0f:static_cast<float>(1u<<wire[0x71]);
        textureLod[0]=draw.textureQScale;
        mipK=targetSample ? 0:ReadU16(wire+0x72)&0xfff;
        if(mipK&0x800)mipK-=0x1000;
        if(draw.kind==EcstasyDrawKind::SolidStrip) {
            Require(draw.strip,"Mip-mapped model lost its original strip");
            // CalcAutoK10C0F0 retains16 bits, but SetMipMapK11C328 gets
            // lbu+3C and VU01E8..0220 copies that unsigned byte into TEX1 K.
            mipK=static_cast<std::uint8_t>(draw.strip->autoK);
        } else if(draw.kind==EcstasyDrawKind::WorldPolygon || draw.kind==EcstasyDrawKind::WorldStrip) {
            // Immediate polygon110040 and strip110564 headers replicate
            // zero into this same K lane before the common VU program.
            mipK=0;
        }
        textureLod[1]=static_cast<float>(mipK)*0.0625f;
        if(draw.kind==EcstasyDrawKind::SolidStrip || draw.kind==EcstasyDrawKind::WorldStrip ||
            draw.kind==EcstasyDrawKind::WorldPolygon || particle || mirrorOverlay || screenPolygon) {
            // Particle direct packets carry PRIM0x54 (ABE1) and pass through
            // the very same AttachSolid/Alpha texture contexts. Their own
            // packet does not override ALPHA, TEST or ZBUF.
            // Final AttachMicroCode10AD78 enables PRIM.ABE for these packets.
            // CreateTextureContext108CC0 writes ALPHA from descriptor76/77;
            // descriptor4D only controls ordering, including unsorted shadows.
            const auto alpha=wire[0x76];
            if(!screenPolygon || !(draw.rasterState[1]&0x00ff0000u)) {
                batch.blend=(alpha&3u)|(((alpha>>2)&3u)<<8)|
                    (((alpha>>4)&3u)<<16)|(((alpha>>6)&3u)<<24);
                batch.blendConstant=static_cast<float>(wire[0x77])/128.0f;
            }
            // Final AttachSolidPolys10BC00..10BC38 and AttachAlphaPolys10BA24..10BA4C
            // choose context bit0 from descriptor4F OR runtime74, independently
            // of the sorting lane4D. Contexts0/2 carry TEST GREATER with AREF48;
            // contexts1/3 carry GEQUAL0 (PAL105AC0 UpdateGifTags). Alpha is
            // expressed in the same128-unit GS range by this native shader.
            const bool fullAlpha=(wire[0x4f]!=0) || draw.texture->drawFlag4Enabled;
            batch.alphaTest=fullAlpha || draw.target->id==14 ? 0:2;
            // The same source context bit1 is descriptor50 gated by the
            // captured original Z-write state, not by depth sorting.
            batch.depthWrite=draw.zWriteEnabled && wire[0x50]!=0;
        }
        Require((batch.textureFunction>=0 && batch.textureFunction<=3) || batch.textureFunction==12 || batch.textureFunction==14 || batch.textureFunction==15,"Invalid authored GS texture function");
        if(draw.lightMaterial && draw.lightMaterial->nativePcPaint>=3 && !reflection) {
            batch.blend=draw.rasterState[0];batch.blendConstant=static_cast<float>(draw.rasterState[1])/128.0f;
            batch.depthWrite=false;batch.alphaTest=0;
            batch.textureFunction=draw.pcGlassMask?0:13;
        }
        if(draw.pcGlassMask) {
            // The PC source mask must overwrite A even where t0.a is zero.
            // Donor body TEST/Z-write/TFX fields describe the base paint,
            // not this alpha-only operand for the following reflection.
            batch.blend=draw.rasterState[0];batch.blendConstant=static_cast<float>(draw.rasterState[1])/128.0f;
            // t0.a is independent of the glass vertex coverage/alphaScale.
            batch.depthWrite=false;batch.alphaTest=0;batch.textureFunction=1;
        }
        } else {
            batch.textureFunction=0;batch.minification=2;batch.lodScale=1;textureLod={{0,0}};
        }
        if(draw.kind==EcstasyDrawKind::SolidStrip && draw.strip && draw.strip->pcTrack) {
            const auto& track=*draw.strip->pcTrack;batch.pcTrack=&track;
            batch.trackFog=track.sourceFogEnabled?frame.SourceTrackFog(track.sourceSky,draw.view?draw.view->id:-1):std::array<float,4>{};
            for(std::size_t axis=0;axis<2;++axis)batch.trackScroll[axis]=track.scrollRate[axis]*frame.TextureTime();
            batch.textureFunction=15+static_cast<std::int32_t>(track.technique);
            batch.alphaTest=static_cast<std::int32_t>(track.alphaReference | (track.alphaCompare<<8) |
                (track.depthCompare<<16) | (track.cullEnable<<20) | (track.cullMode<<21));
            batch.depth=track.depthCompare!=0;batch.depthWrite=draw.zWriteEnabled && track.depthWrite!=0;
            batch.blend=!track.blendEnabled || (track.sourceBlend==2 && track.destinationBlend==1) ?
                0x00000202u:(track.destinationBlend==2?0x01000200u:0x01000100u);
            batch.untextured=untexturedTrack;batch.screenLinearColor=false;batch.sampledTarget=-1;
            for(std::size_t stage=0;stage<4;++stage) {
                auto* texture=track.textures[stage]?textureInfoForDescriptor(track.textures[stage]):nullptr;
                Require(!track.textureKeys[stage] || texture,"PC-track stage lost its canonical loaded image");
                batch.trackTextures[stage]=texture?resolveTexture(*texture,false):batch.texture;
            }
        }
        // Source targets are authored in the original display coordinates;
        // viewport scaling maps them to the selected native output resolution.
        const float displayWidth=static_cast<float>(draw.target->width);
        const float displayHeight=static_cast<float>(draw.target->height);
        const auto outputWidth=destination ? renderedTargets.at(destination).width:options.width;
        const auto outputHeight=destination ? renderedTargets.at(destination).height:options.height;
        auto placement=EcstasyUiPlacement::OriginalCanvas;
        if (rearSample) placement=EcstasyUiPlacement::CenteredCanvas;
        else if (draw.kind==EcstasyDrawKind::FlailerPolygon && (draw.rasterState[1]&0x01000000u))
            placement=draw.uiPlacement;
        if (placement==EcstasyUiPlacement::HudLeftDuringRace)
            placement=frame.ApplicationState()==6 ? EcstasyUiPlacement::HudLeft : EcstasyUiPlacement::OriginalCanvas;
        if (draw.kind==EcstasyDrawKind::FlailerPolygon && placement==EcstasyUiPlacement::OriginalCanvas &&
            !frame.InGamePresentation())
            placement=EcstasyUiPlacement::CenteredCanvas;
        // Display calibration translates the composited display, including
        // the mirror overlay, but does not shift the offscreen image.
        const auto translation=destination ? std::array<double,2>{}:frame.DisplayTranslation();
        const auto& raster=resolveViewport(*draw.target,destination,placement,outputWidth,outputHeight,translation);
        batch.viewport=raster.viewport;batch.scissor=raster.scissor;
        const auto& clipScale=raster.clipScale;
        const auto& clipOffset=raster.clipOffset;
        float canvasWidth=640.0f,canvasHeight=480.0f;
        std::array<float,2> imageScale{{1.0f,1.0f}};
        if(placement==EcstasyUiPlacement::FitImage) {
            Require(draw.polygon,"Movie has no authored presentation rectangle");
            // The movie strip starts at (0,0) and retains the authored display
            // dimensions, which account for the anamorphic source texture.
            const auto& corner=draw.polygon->vertices[2];
            canvasWidth=corner.position[0];canvasHeight=corner.position[1];
            if(canvasWidth<=0.0f || canvasHeight<=0.0f)continue;
            const float aspect=displayWidth*canvasHeight/(displayHeight*canvasWidth);
            imageScale={{std::min(1.0f,1.0f/aspect),std::min(1.0f,aspect)}};
        } else if(placement==EcstasyUiPlacement::CoverCanvas) {
            const float aspect=displayWidth*canvasHeight/(displayHeight*canvasWidth);
            imageScale={{std::max(1.0f,1.0f/aspect),std::max(1.0f,aspect)}};
        }
        const double maximumDepth=draw.target->format==0x31 ? 16777215.0:65535.0;
        if(!ui && !particle) {
            const auto* projection=draw.Projection().data();
            const std::array<float,5> key{{projection[10],projection[11],projection[14],projection[15],
                static_cast<float>(draw.target->format)}};
            if(!depthRangeValid || key!=lastDepthProjection) {
                lastDepthRange=ecstasyNativeDepthRange(projection,draw.target->format,frame.SourceDepthDirect());
                lastDepthProjection=key;depthRangeValid=true;
            }
            batch.viewport.minDepth=lastDepthRange[0];batch.viewport.maxDepth=lastDepthRange[1];
        }
        if(rearSample) {
            // B24: the camera image is sampled into the authored PAL
            // 160..352 x 20..84 quadrilateral. Constrain Vulkan raster
            // to those pixel centres after the native viewport mapping,
            // avoiding a visible camera strip beyond the mirror's edge.
            // The original mask, textured overlay, UV and view remain live.
            const auto& extent=frame.SourceDisplayExtent();
            const auto mirror=ecstasyNativeMirrorScissor(
                raster.unclipped.x,raster.unclipped.y,
                raster.unclipped.width,raster.unclipped.height,
                extent[0],extent[1],outputWidth,outputHeight,
                translation[0]*outputWidth,translation[1]*outputHeight);
            const auto x0=std::max(batch.scissor.offset.x,mirror.left);
            const auto y0=std::max(batch.scissor.offset.y,mirror.top);
            const auto x1=std::min(batch.scissor.offset.x+
                static_cast<std::int32_t>(batch.scissor.extent.width),mirror.right);
            const auto y1=std::min(batch.scissor.offset.y+
                static_cast<std::int32_t>(batch.scissor.extent.height),mirror.bottom);
            batch.scissor={{x0,y0},{static_cast<std::uint32_t>(std::max(x0,x1)-x0),
                static_cast<std::uint32_t>(std::max(y0,y1)-y0)}};
        }
        // The final draw submission already rejects a zero-area scissor.
        // Do it before transforming/lighting every vertex and building an
        // index buffer: no pixel can be emitted, and target/texture ownership
        // has already been processed exactly as in the existing path.
        if (!batch.scissor.extent.width || !batch.scissor.extent.height) continue;
        auto position=[&](const float input[3]) {
            std::array<float,4> result{};
            if(ui) {
                // ScaleCoordinates is byte97. Flailer authored coordinates
                // use its640x480 design space; the target decides pixel size.
                const bool scaled=(draw.rasterState[1]&0x01000000u)!=0;
                const auto& sourceExtent=frame.SourceDisplayExtent();
                const float width=rearSample ? static_cast<float>(sourceExtent[0]):scaled ? canvasWidth:displayWidth;
                const float height=rearSample ? static_cast<float>(sourceExtent[1]):scaled ? canvasHeight:displayHeight;
                float projectedDepth=0.0f;
                if(layeredUi || rearSample || mirrorOverlay || filter || screenPolygon) {
                    // Final ePoly::Render10FC74..10FCE4: byte98 selects the
                    // logical layer table2C9E70. Background20..24 uses its
                    // small direct GS Z; all foreground layers use MaxZ-table.
                    // Keeping every UI primitive at z=0 with depth disabled
                    // incorrectly covered the preceding opaque frontend car.
                    static constexpr float layerDepths[29]={10,11,12,13,14,15,16,17,18,19,20,21,22,23,24,25,
                        5,6,7,8,5,4,3,2,1,1,2,3,4};
                    Require(draw.view && draw.view->matricesCalculated,
                        "Polygon source depth lacks its calculated view");
                    float sourceDepth=input[2];
                    if(layeredUi) {
                        const auto layer=convertFloatToInt32(input[2]);
                        Require(layer>=0 && layer<29,"Flailer logical depth has no authored layer");
                        const float maximum=draw.target->format==0x31 ? 16777215.0f:65535.0f;
                        sourceDepth=layer>=20 && layer<=24 ? layerDepths[layer]:maximum-layerDepths[layer];
                    }
                    // Byte98==0 (RVM/Sun/filters) uses direct Z. Preserve all
                    // original layer distinctions in the same reversed GS-Z
                    // interval as world/particles, including polygons ahead
                    // of the world's near plane. Clamping them to that plane
                    // makes priority0 movie panels disappear behind layer10.
                    const double normalized=static_cast<double>(sourceDepth)/maximumDepth;
                    projectedDepth=static_cast<float>(frame.SourceDepthDirect()?normalized:1.0-normalized);
                }
                const float x=filter ? input[0]-static_cast<float>(draw.target->left):input[0];
                const float y=filter ? input[1]-static_cast<float>(draw.target->top):input[1];
                result={(x*2.0f/width-1.0f)*imageScale[0],
                    (y*2.0f/height-1.0f)*imageScale[1],projectedDepth,1.0f};
            } else {
                eMulVector3(result.data(),draw.LocalToClip().data(),input);
                // Original perspective clip Z is[-W,+W]; Vulkan is[0,W].
                result[2]=(result[2]+result[3])*0.5f;
            }
            if(translation[0]!=0.0 || translation[1]!=0.0) {
                result[0]=static_cast<float>(result[0]*clipScale[0]+result[3]*clipOffset[0]);
                result[1]=static_cast<float>(result[1]*clipScale[1]+result[3]*clipOffset[1]);
            }
            return result;
        };
        if(draw.kind==EcstasyDrawKind::SolidStrip || reflection || specular) {
            batch.nativeGpuPosition=options.streamLodBias && !options.compactInstanceRecords &&
                nativeMultiDraw && mipK>=0 && mipK<=255 ? 9u:1u;
            Require(std::isfinite(draw.textureQScale),"Native solid texture Q scale is nonfinite");
            batch.nativeTextureQScale=draw.textureQScale;
            batch.nativeLodBias=textureLod[1];
            batch.nativeLocalToClip=&draw.LocalToClip();
            Require(draw.transform && draw.transform->finiteLocalToClip,"Native solid projection matrix is nonfinite");
            batch.nativeClipMapping={{static_cast<float>(clipScale[0]),static_cast<float>(clipScale[1]),
                static_cast<float>(clipOffset[0]),static_cast<float>(clipOffset[1])}};
            Require(draw.strip!=nullptr,"Vulkan solid draw has no actual strip");const auto& strip=*draw.strip;
            const auto count=strip.positions.size();Require(strip.textureCoordinates.size()==count && strip.colors.size()==count,
                "Original strip vertex/color/UV extents differ");
            Require(count<=48,"Vulkan strip exceeds the original packet vertex extent");
            const bool lit=(draw.drawFlags&0xc0u)!=0;
            if(lit || reflection)Require(draw.Lighting() && draw.lightMaterial && strip.normals.size()==count,
                "Lit strip lacks its source context, material or signed normal payload");
            float scroll[2]{};
            const auto* textureRecord=draw.orderingTexture ? draw.orderingTexture->descriptor->authoredRecord:
                draw.texture ? draw.texture->descriptor->authoredRecord:nullptr;
            const auto scrollMode=textureRecord && !reflection ? static_cast<std::int8_t>(textureRecord[0x79]):0;
            if(scrollMode) {
                // CreateTextureContext108D80..108E4C writes S,T,T,S to its
                //+70 vector; UNPACK at10913C places it atVU30F. The ordinary
                //strip program0E08/0F40 adds it before perspective division.
                const bool override=textureAnimationScrollSpeed[0]!=0.0f || textureAnimationScrollSpeed[1]!=0.0f;
                for(std::size_t axis=0;axis<2;++axis) {
                    const auto rate=override ? textureAnimationScrollSpeed[axis]/
                        static_cast<float>(static_cast<std::int16_t>(ReadU16(textureRecord+0x24+axis*2))):
                        ReadNativeRenderFloat(textureRecord+0x7c+axis*4);
                    scroll[axis]=TextureInfo::GetScroll(frame.TextureTime(),rate,
                        override ? textureAnimationScrollMode:scrollMode,
                        override ? textureAnimationScrollInterval:ReadNativeRenderFloat(textureRecord+0x84));
                }
            }
            // A resident hit already owns validated first-use topology.
            // The public source snapshot is still checked once per Gather.
            VkSolidStripJob job;job.draw=&draw;
            job.scroll={{scroll[0],scroll[1]}};job.lod=textureLod;
            // Camera/view mip selection changes neither topology nor source
            // vertex bytes. All solid shaders now read Q and K per draw.
            // Zero unused vertex lanes so every view shares one raw payload.
            if(options.streamLodBias)job.lod={{0,0}};
            job.glyphBoundsIndex=glyphBoundsIndex;job.reflection=reflection;job.targetSample=targetSample;
            job.lineTopology=batch.wireframe;
            batch.nativeShadingIndex=batch.pcTrack?0:nativeFrameShading.Capture(job,gatheredGlyphBounds);
            // PCO1 changes selected triangle indices, never raw vertices or
            // extra UVs. Reuse the immutable full strip and stream only the
            // view's exact remapped indices. Capacity misses retain the same
            // original transient path and source-owner mask.
            const bool viewMasked=batch.pcTrack && draw.pcTrackDisableMask;
            VkSolidTopology topology;
            if(viewMasked) {
                topology=DecodeNativeSolidTopology(strip,job.lineTopology,draw.pcTrackDisableMask);
                if(!topology.indexCount)continue;
            }
            const bool residentAllowed=!batch.pcTrack || (options.sourceTrackResident &&
                (!viewMasked || options.sourceTrackMaskedResident));
            bool prepare=false;auto* resident=residentAllowed?residentGeometry.Acquire(job,prepare):nullptr;
            if(!resident) {
                if(!viewMasked)topology=DecodeNativeSolidTopology(strip,job.lineTopology,draw.pcTrackDisableMask);
                job.count=topology.count;job.sourceOrder=topology.sourceOrder;
                if(!topology.indexCount)continue;
            }
            std::uint32_t firstVertex;
            if(resident) {
                firstVertex=resident->slot*static_cast<std::uint32_t>(VkResidentGeometryCache::VerticesPerSlot);
                batch.residentGeometry=true;job.destination=0;job.residentOutput=resident->payload->shadow.data();
                residentFrameVertices+=job.count;
                if(viewMasked) {
                    residentGeometry.RemapViewTopology(*resident,topology,job.lineTopology);
                    Require(elementIndices.size()+topology.indexCount<=std::numeric_limits<std::uint32_t>::max(),
                        "Native view-selected frame indices exceed32-bit draw range");
                    batch.first=static_cast<std::uint32_t>(elementIndices.size());batch.count=topology.indexCount;
                    batch.viewMaskedResidentIndices=true;
                    for(std::size_t index=0;index<topology.indexCount;++index)
                        elementIndices.push_back(firstVertex+topology.indices[index]);
                } else {
                    Require(residentFrameIndices+resident->indexCount<=std::numeric_limits<std::uint32_t>::max(),
                        "Native resident frame index count exceeds32-bit draw range");
                    Require(gatheredResidentIndexSpans.size()<std::numeric_limits<std::uint32_t>::max(),
                        "Native resident index span count exceeds32-bit range");
                    batch.first=static_cast<std::uint32_t>(residentFrameIndices);batch.count=resident->indexCount;
                    batch.nativeSpanFirst=static_cast<std::uint32_t>(gatheredResidentIndexSpans.size());batch.nativeSpanCount=1;
                    gatheredResidentIndexSpans.push_back(resident);residentFrameIndices+=resident->indexCount;
                }
            } else {
                Require(output.size()+job.count<std::numeric_limits<std::uint32_t>::max(),
                    "Vulkan frame vertex count exceeds32-bit index range");
                firstVertex=static_cast<std::uint32_t>(output.size());job.destination=firstVertex;
                output.resize(output.size()+job.count);prepare=true;
            }
            if(batch.pcTrack) {
                Require(batch.pcTrack->extraUv.size()==count,"PC-track extra UV owner has changed");
                if(resident) {
                    if(prepare) {
                        if(!resident->payload->trackUv)
                            resident->payload->trackUv=std::make_unique<std::array<VkTrackUv,48>>();
                        for(std::size_t index=0;index<job.count;++index)
                            (*resident->payload->trackUv)[index].values=batch.pcTrack->extraUv[job.sourceOrder[index]];
                    }
                }else {
                    gatheredTrackUv.resize(output.size());
                    for(std::size_t index=0;index<job.count;++index)
                        gatheredTrackUv[firstVertex+index].values=batch.pcTrack->extraUv[job.sourceOrder[index]];
                }
                // The dedicated shader receives its matrix directly. It must not
                // enter the unrelated legacy instance-table/indirect grouping.
                batch.nativeGpuPosition=0;
            }
            if(!resident)for(std::size_t index=0;index<topology.indexCount;++index)
                elementIndices.push_back(firstVertex+topology.indices[index]);

            job.workUnits=prepare ? NativePendingVertexWork(job):0;
            if(job.workUnits) {
                if(directSourcePreparation)
                    PrepareNativeSolidStripVertices(job,job.residentOutput ? job.residentOutput:output.data());
                else {nativePendingWork+=job.workUnits;nativeStripJobs.push_back(job);}
            }
        } else if(particle) {
            Require(draw.particleGroup,"Particle draw lost its contiguous group");
            constexpr auto recordSize=VkDrawBatch::ParticleRecordSize;
            const auto tableLimit=std::min<std::size_t>(UINT32_MAX,
                properties.limits.maxStorageBufferRange/sizeof(gatheredGlyphBounds[0]));
            const auto availableRecords=gatheredGlyphBounds.size()<tableLimit ?
                (tableLimit-gatheredGlyphBounds.size())/recordSize:0u;
            const auto quadCount=draw.particleGroup->size();
            if(options.streamTransformBatching && quadCount<=availableRecords) {
                // Each quad is one native instance. Its four corners, depth,
                // UVs and color are the exact values used by the indexed path.
                batch.indexed=false;batch.particleQuads=true;
                batch.first=static_cast<std::uint32_t>(gatheredGlyphBounds.size());
                batch.count=static_cast<std::uint32_t>(quadCount);
                for(const auto& quad:*draw.particleGroup) {
                    for(std::size_t corner=0;corner<4;++corner) {
                        const auto& xy=quad.clipXY[corner];
                        const auto& uv=quad.uv[corner];
                        float x=xy[0],y=xy[1];
                        if(translation[0]!=0.0 || translation[1]!=0.0) {
                            x=static_cast<float>(x*clipScale[0]+clipOffset[0]);
                            y=static_cast<float>(y*clipScale[1]+clipOffset[1]);
                        }
                        if(!(std::isfinite(x) && std::isfinite(y) &&
                            std::isfinite(uv[0]) && std::isfinite(uv[1])))
                            throw std::runtime_error("Nonfinite projected particle corner");
                        gatheredGlyphBounds.push_back({x,y,uv[0],uv[1]});
                    }
                    const auto particleColor=vulkanColor(quad.color,draw.alphaScale);
                    if(!std::isfinite(quad.depth) || !std::isfinite(particleColor[3]))
                        throw std::runtime_error("Nonfinite projected particle depth or alpha");
                    gatheredGlyphBounds.push_back({quad.depth,textureLod[0],textureLod[1],0.0f});
                    gatheredGlyphBounds.push_back(particleColor);
                }
            } else for(const auto& quad:*draw.particleGroup) {
                const auto firstVertex=output.size();
                const auto particleColor=vulkanColor(quad.color,draw.alphaScale);
                for(std::size_t corner=0;corner<4;++corner) {
                    std::array<float,4> point{{quad.clipXY[corner][0],quad.clipXY[corner][1],quad.depth,1.0f}};
                    if(translation[0]!=0.0 || translation[1]!=0.0) {
                        point[0]=static_cast<float>(point[0]*clipScale[0]+clipOffset[0]);
                        point[1]=static_cast<float>(point[1]*clipScale[1]+clipOffset[1]);
                    }
                    append({point,{{quad.uv[corner][0],quad.uv[corner][1],1.0f}},particleColor});
                }
                for(const auto corner:{0u,1u,2u,1u,3u,2u})
                    elementIndices.push_back(static_cast<std::uint32_t>(firstVertex+corner));
            }
            statistics.particles+=draw.particleGroup->size();
        } else if(draw.kind==EcstasyDrawKind::WorldStrip || remap) {
            Require(draw.worldStrip,"Vulkan world strip has no retained vertices");
            const auto& strip=*draw.worldStrip;
            const auto firstVertex=output.size();
            if(strip.size()>=3)for(const auto& source:strip) {
                auto vertexColor=vulkanColor(source.color,draw.alphaScale);
                if(targetSample)vertexColor[3]*=128.0f/255.0f;
                append({position(source.position.data()),source.textureCoordinate,vertexColor});
            }
            for(std::size_t triangle=2;triangle<strip.size();++triangle) {
                const std::size_t triangleIndices[]={triangle-2+(triangle&1u),triangle-1-(triangle&1u),triangle};
                for(auto index:triangleIndices)elementIndices.push_back(static_cast<std::uint32_t>(firstVertex+index));
            }
        } else {
            Require(draw.polygon!=nullptr,"Vulkan polygon draw has no actual polygon");
            // ePoly stores perimeter vertices; native triangles retain the
            // source's0,1,3,2 packet strip winding without a crossed diagonal.
            const std::size_t polygonIndices[]={0,1,3,1,2,3};
            std::array<std::uint32_t,4> decoded{};unsigned decodedMask{};
            for(auto index:polygonIndices) {
                if(decodedMask&(1u<<index)) {elementIndices.push_back(decoded[index]);continue;}
                const auto& source=draw.polygon->vertices[index];
                auto vertexColor=vulkanColor(source.color,draw.alphaScale);
                // Uploaded GS textures store alpha in raw8-bit units; the
                // native color attachment already stores the shader's logical
                // alpha. Undo only that upload-specific alpha conversion when
                // sampling this GPU target through the common TFX0 shader.
                if(targetSample)vertexColor[3]*=128.0f/255.0f;
                auto projected=position(source.position.data());
                auto sampledUV=source.textureCoordinate;
                if(rearSample)sampledUV[0]=ecstasyNativeMirrorMaskedSampleU(sampledUV[0]);
                if(filter && draw.sampledPreviousFrame && destination==0) {
                    // The previous image already contains the translated
                    // display. Sampling at current fragment pixel centres
                    // keeps the history aligned up to the split boundary.
                    sampledUV[0]=(batch.viewport.x+(projected[0]+1.0f)*0.5f*batch.viewport.width)/outputWidth;
                    sampledUV[1]=(batch.viewport.y+(projected[1]+1.0f)*0.5f*batch.viewport.height)/outputHeight;
                }
                decoded[index]=append({projected,sampledUV,vertexColor});
                decodedMask|=1u<<index;elementIndices.push_back(decoded[index]);
            }
        }
        Require(elementIndices.size()<=std::numeric_limits<std::uint32_t>::max(),"Vulkan frame index count exceeds32-bit draw range");
        if(!batch.residentGeometry && !batch.particleQuads)
            batch.count=static_cast<std::uint32_t>(elementIndices.size())-batch.first;
        if(batch.count && batch.scissor.extent.width && batch.scissor.extent.height) {
            // A Vulkan draw is only a transport boundary. Concatenate adjacent
            // triangles when every consumed GPU state value agrees. Original
            // packet order, texture versions, alpha/depth, and target changes
            // are untouched; no sorting or transparency approximation occurs.
            if(!batches.empty() && (!batch.pcTrack || options.sourceTrackBatching) && batch.Continues(batches.back())) {
                batches.back().count+=batch.count;batches.back().nativeSpanCount+=batch.nativeSpanCount;
            } else batches.push_back(batch);
        }
    }
    if(!directSourcePreparation) {
        const auto prepareJob=[&](std::size_t jobIndex) {
            const auto& job=nativeStripJobs[jobIndex];
            PrepareNativeSolidStripVertices(job,job.residentOutput ? job.residentOutput:output.data());
        };
        if(nativePendingWork<8192 || nativeStripJobs.size()<64) {
            for(std::size_t index=0;index<nativeStripJobs.size();++index)prepareJob(index);
        } else {
            // Chunk by actual cold vertices and available processors. The
            // shared pool drains all disjoint writes, including failures,
            // before resident publication or unwinding borrowed frame input.
            const auto shares=static_cast<std::size_t>(nativeWorkers)*4;
            const auto budget=std::clamp<std::size_t>(nativePendingWork/shares+(nativePendingWork%shares!=0),512,8192);
            std::size_t first=0,work=0;
            for(std::size_t index=0;index<nativeStripJobs.size();++index) {
                work+=nativeStripJobs[index].workUnits;
                if(work>=budget) {nativeWorkRanges.push_back({first,index+1});first=index+1;work=0;}
            }
            if(first<nativeStripJobs.size())nativeWorkRanges.push_back({first,nativeStripJobs.size()});
            const auto workers=static_cast<unsigned>(std::min<std::size_t>(nativeWorkers,nativeWorkRanges.size()));
            RunNativeSceneJobs(nativeWorkRanges.size(),[&](std::size_t rangeIndex) {
                const auto& range=nativeWorkRanges[rangeIndex];
                for(auto index=range.first;index<range.last;++index)prepareJob(index);
            },1,workers);
        }
    }
    residentGeometry.CompletePreparation();
    ResolveNativeResidentIndices(residentGeometry,residentIndexCache,gatheredResidentIndexSpans,
        elementIndices,batches,gatheredFixedIndexSlots,gatherSerial);
    // GPU records own values. The CPU input lookup holds no shared owners;
    // its borrows are invalidated by Clear() before the next Gather reads
    // any entry. Do not clear the same lookup twice per preparation.
}

EcstasyNativeMirrorPresentation EcstasyVulkanDevice::Storage::MirrorPresentation(const EcstasyFrame& frame) const
{
    const bool needed=std::any_of(frame.Commands().begin(),frame.Commands().end(),
        [](const EcstasyDrawCommand& draw) {
            return (draw.target && draw.target->id==7) ||
                (draw.sampledTarget && draw.sampledTarget->id==7);
        });
    if(!needed)return {};
    const auto sourceExtent=frame.SourceDisplayExtent();
    return ecstasyNativeMirrorPresentation(options.width,options.height,
        static_cast<std::uint32_t>(sourceExtent[0]),static_cast<std::uint32_t>(sourceExtent[1]),
        options.width,options.height,properties.limits.maxImageDimension2D);
}

bool EcstasyVulkanDevice::Storage::CanGatherBeforeCompletion(const EcstasyFrame& frame,
    const EcstasyNativeMirrorPresentation& mirror,const VkNativeFrameTextureReferences& frameTextures)
{
    // Gather touches no native allocation or mapped GPU bytes when every
    // image already matches the sealed source and all sampled extents exist.
    // Texture replacement and target creation remain after the prior fence.
    const auto targetReady=[&](std::int32_t id,std::uint32_t width,std::uint32_t height) {
        const auto found=renderedTargets.find(id);
        return found!=renderedTargets.end() && found->second.width==width && found->second.height==height;
    };
    if(!targetReady(0,options.width,options.height))return false;
    bool neutralChecked=false,neutralReady=false;
    std::array<const EcstasyRenderTarget*,15> readyTargets{};
    std::array<unsigned,15> readyDescriptors{};
    for(const auto& draw:frame.Commands()) {
        if(!draw.target)return false;
        // The first textureless PC Gouraud strip needs the device-owned
        // neutral binding. Creating it is GPU work and belongs after the
        // preceding fence, just like every other cold image allocation.
        if(NativeUntexturedPcGouraud(draw)) {
            if(!neutralChecked) {
                neutralChecked=true;
                neutralReady=std::any_of(textures.begin(),textures.end(),
                    [](const auto& texture){return texture.backendNeutral;});
            }
            if(!neutralReady)return false;
        }
        for(const auto* target:{draw.target,draw.sampledTarget})if(target && target->id>=7) {
            if(static_cast<std::size_t>(target->id)>=readyTargets.size())return false;
            auto& ready=readyTargets[static_cast<std::size_t>(target->id)];
            if(ready==target)continue;
            if(!targetReady(target->id,target->id==7 ? mirror.rasterWidth:static_cast<std::uint32_t>(target->width),
                target->id==7 ? mirror.rasterHeight:static_cast<std::uint32_t>(target->height)))return false;
            ready=target;
        }
        if(draw.sampledTarget) {
            const auto id=draw.sampledTarget->id>=7 ? draw.sampledTarget->id:0;
            auto& ready=readyDescriptors[static_cast<std::size_t>(id)];
            const unsigned context=draw.sampledPreviousFrame ? 2u:1u;
            if(ready&context)continue;
            const auto found=renderedTargets.find(id);
            if(found==renderedTargets.end() ||
                (draw.sampledPreviousFrame ? found->second.previousDescriptor:found->second.descriptor)==VK_NULL_HANDLE)return false;
            ready|=context;
        }
    }
    const auto& referenced=frameTextures.Get();
    if(referenced.size()>4096 || textures.size()>4096)return false;
    for(const auto& key:referenced) {
        const auto found=textureIndices.find(key);
        if(found==textureIndices.end())return false;
        auto& texture=textures[found->second];
        ++statistics.textureValidations;
        if(!texture.Matches(*key.source))return false;
        texture.validatedGather=gatherSerial;
    }
    return true;
}

void ecstasy_detail::RemapPreparedTextureIndices(std::vector<VkDrawBatch>& batches,
    const std::vector<VkNativeTextureKey>& previousKeys,const std::vector<VkDrawTexture>& current,
    const std::unordered_map<VkNativeTextureKey,std::size_t,VkNativeTextureKeyHash>& currentIndices)
{
    // Fence-gated retirement may compact the texture vector after CPU
    // preparation. Batches store indices, so repair them by their exact old
    // image/context key. All four PC-track descriptor slots are consumed,
    // including the neutral binding of a source textureless Gouraud strip.
    const auto remap=[&](std::size_t previous) {
        Require(previous<previousKeys.size(),"Prepared draw lost its cached texture key");
        const auto& key=previousKeys[previous];
        if(!key.source) {
            // Backend-neutral images have no game TextureInfo identity and
            // deliberately do not enter textureIndices. Retirement retains
            // the one real neutral Vulkan image but may move its vector slot.
            const auto neutral=std::find_if(current.begin(),current.end(),
                [](const auto& texture){return texture.backendNeutral;});
            Require(neutral!=current.end(),"Texture retirement removed the neutral track binding");
            return static_cast<std::size_t>(neutral-current.begin());
        }
        const auto found=currentIndices.find(key);
        Require(found!=currentIndices.end() && found->second<current.size(),
            "Texture retirement removed a referenced prepared image");
        return found->second;
    };
    for(auto& batch:batches) {
        if(batch.sourceViewportClear)continue;
        if(batch.pcTrack) {
            batch.texture=remap(batch.texture);
            for(auto& stage:batch.trackTextures)stage=remap(stage);
            continue;
        }
        // Native PC glass13 uses its atlas; reflected12/14/15 use a pack
        // image only in contexts without a sampled render target. Filter10
        // also owns a real source image. Fog/focus/feedback/AA own targets.
        if(batch.sampledTarget>=0)continue;
        if((batch.textureFunction>=0 && batch.textureFunction<=3) || batch.textureFunction==10 ||
            (batch.textureFunction>=12 && batch.textureFunction<=15))batch.texture=remap(batch.texture);
    }
}

void EcstasyVulkanDevice::Storage::RemapGatheredTextures(std::vector<VkDrawBatch>& batches) const
{
    RemapPreparedTextureIndices(batches,gatheredTextureKeys,textures,textureIndices);
}

std::uint32_t EcstasyVulkanDevice::Storage::AddBatchTexture(std::uint32_t page,std::size_t texture)
{
    auto& slot=batchTextureSlots[texture];
    if(slot.page==page)return slot.first;
    auto& images=texturePages[page].images;
    if(images.size()==batchTextureCapacity*3u)return VkDrawBatch::NoTexturePage;
    const auto& source=textures[texture];
    constexpr auto layout=VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    slot={page,static_cast<std::uint32_t>(images.size())};
    images.push_back({source.sampler,source.image.view,layout});
    images.push_back({source.magnifiedSampler,source.image.view,layout});
    images.push_back({source.uiSampler,source.image.view,layout});
    return slot.first;
}

std::uint32_t EcstasyVulkanDevice::Storage::AddBatchTarget(std::uint32_t page,const VkDrawBatch& batch)
{
    Require(batch.sampledTarget>=0 && batch.sampledTarget<15,"GPU palette target is invalid");
    auto& slot=batchTargetSlots[static_cast<std::size_t>(batch.sampledTarget)*2u+batch.sampledPreviousFrame];
    if(slot.page==page)return slot.first;
    auto& images=texturePages[page].images;
    if(images.size()==batchTextureCapacity*3u)return VkDrawBatch::NoTexturePage;
    const auto& source=renderedTargets.at(batch.sampledTarget);
    const auto view=batch.sampledPreviousFrame ?
        (source.previousReflectionSampleView?source.previousReflectionSampleView:source.previous.view):
        (source.reflectionSampleView?source.reflectionSampleView:source.color.view);
    Require(view && source.sampler && source.magnifiedSampler,"GPU palette lost its actual target image/samplers");
    constexpr auto layout=VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    slot={page,static_cast<std::uint32_t>(images.size())};
    images.push_back({source.sampler,view,layout});
    images.push_back({source.magnifiedSampler,view,layout});
    images.push_back({source.magnifiedSampler,view,layout});
    return slot.first;
}

void EcstasyVulkanDevice::Storage::UploadBatchTextures()
{
    Require(!nativeSubmissionPending,"Material descriptor update requires completed GPU draws");
    for(auto& page:texturePages) {
        if(!page.used)continue;
        const auto same=[](const VkDescriptorImageInfo& left,const VkDescriptorImageInfo& right) {
            return left.sampler==right.sampler && left.imageView==right.imageView && left.imageLayout==right.imageLayout;
        };
        if(page.textureGeneration==batchTextureGeneration && page.images.size()==page.uploadedImages.size() &&
            std::equal(page.images.begin(),page.images.end(),page.uploadedImages.begin(),same))continue;
        if(!page.pool) {
            const VkDescriptorPoolSize size{VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,batchTextureCapacity*3u};
            VkDescriptorPoolCreateInfo pool{};pool.sType=VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
            pool.maxSets=1;pool.poolSizeCount=1;pool.pPoolSizes=&size;
            vkRequired(vkCreateDescriptorPool(device,&pool,nullptr,&page.pool),"vkCreateDescriptorPool(batch textures)");
        }
        if(!page.descriptor) {
            VkDescriptorSetAllocateInfo allocate{};allocate.sType=VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
            allocate.descriptorPool=page.pool;allocate.descriptorSetCount=1;allocate.pSetLayouts=&batchTextureLayout;
            vkRequired(vkAllocateDescriptorSets(device,&allocate,&page.descriptor),"vkAllocateDescriptorSets(batch textures)");
        }
        VkWriteDescriptorSet write{};write.sType=VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        write.dstSet=page.descriptor;write.descriptorType=VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
        write.descriptorCount=static_cast<std::uint32_t>(page.images.size());write.pImageInfo=page.images.data();
        WriteDescriptors(1,&write);
        page.uploadedImages=page.images;
        page.textureGeneration=batchTextureGeneration;
    }
}

void EcstasyVulkanDevice::Storage::CloseGeneratedCommands() noexcept
{
    if(generatedSet)destroyGeneratedSet(device,generatedSet,nullptr);
    if(generatedLayout)destroyGeneratedLayout(device,generatedLayout,nullptr);
    generatedSet=VK_NULL_HANDLE;generatedLayout=VK_NULL_HANDLE;generatedInitialPipeline=VK_NULL_HANDLE;
    Destroy(generatedStream);Destroy(generatedStaging);Destroy(generatedScratch);
    generatedPipelineIndices.clear();generatedPipelinesPublished=0;generatedRequirements.clear();
    generatedSequences.clear();for(auto& ranges:generatedRanges)ranges.clear();
}

void EcstasyVulkanDevice::Storage::BuildGeneratedCommands()
{
    generatedSequences.clear();for(auto& ranges:generatedRanges)ranges.clear();
    if(!nativeGeneratedCommands || !indirectCommands.address)return;
    const auto capacity=std::min(generatedProperties.maxIndirectPipelineCount,4096u);
    for(const auto& entry:pipelines)if(std::get<16>(entry.first) &&
        generatedPipelineIndices.find(entry.second)==generatedPipelineIndices.end() && generatedPipelineIndices.size()<capacity)
        generatedPipelineIndices.emplace(entry.second,static_cast<std::uint32_t>(generatedPipelineIndices.size()));
    if(generatedPipelineIndices.empty())return;
    if(!generatedLayout) {
        VkIndirectCommandsExecutionSetTokenEXT execution{VK_INDIRECT_EXECUTION_SET_INFO_TYPE_PIPELINES_EXT,
            VK_SHADER_STAGE_VERTEX_BIT|VK_SHADER_STAGE_FRAGMENT_BIT};
        VkIndirectCommandsPushConstantTokenEXT push{{VK_SHADER_STAGE_VERTEX_BIT|VK_SHADER_STAGE_FRAGMENT_BIT,8,4}};
        std::array<VkIndirectCommandsLayoutTokenEXT,3> tokens{};
        for(auto& token:tokens)token.sType=VK_STRUCTURE_TYPE_INDIRECT_COMMANDS_LAYOUT_TOKEN_EXT;
        tokens[0].type=VK_INDIRECT_COMMANDS_TOKEN_TYPE_EXECUTION_SET_EXT;tokens[0].data.pExecutionSet=&execution;
        tokens[1].type=VK_INDIRECT_COMMANDS_TOKEN_TYPE_PUSH_CONSTANT_EXT;tokens[1].data.pPushConstant=&push;tokens[1].offset=4;
        tokens[2].type=VK_INDIRECT_COMMANDS_TOKEN_TYPE_DRAW_INDEXED_COUNT_EXT;tokens[2].offset=8;
        VkIndirectCommandsLayoutCreateInfoEXT create{};create.sType=VK_STRUCTURE_TYPE_INDIRECT_COMMANDS_LAYOUT_CREATE_INFO_EXT;
        create.shaderStages=execution.shaderStages;create.indirectStride=sizeof(GeneratedSequence);
        create.flags=VK_INDIRECT_COMMANDS_LAYOUT_USAGE_EXPLICIT_PREPROCESS_BIT_EXT;
        create.pipelineLayout=pipelineLayout;create.tokenCount=static_cast<std::uint32_t>(tokens.size());create.pTokens=tokens.data();
        // Ordered sequences preserve all source alpha/depth/blending ordering.
        vkRequired(createGeneratedLayout(device,&create,nullptr,&generatedLayout),"vkCreateIndirectCommandsLayoutEXT");
    }
    if(!generatedSet) {
        VkIndirectExecutionSetPipelineInfoEXT pipelinesInfo{};
        pipelinesInfo.sType=VK_STRUCTURE_TYPE_INDIRECT_EXECUTION_SET_PIPELINE_INFO_EXT;
        for(const auto& entry:generatedPipelineIndices)if(entry.second==0)generatedInitialPipeline=pipelinesInfo.initialPipeline=entry.first;
        pipelinesInfo.maxPipelineCount=capacity;
        VkIndirectExecutionSetCreateInfoEXT create{};create.sType=VK_STRUCTURE_TYPE_INDIRECT_EXECUTION_SET_CREATE_INFO_EXT;
        create.type=VK_INDIRECT_EXECUTION_SET_INFO_TYPE_PIPELINES_EXT;create.info.pPipelineInfo=&pipelinesInfo;
        vkRequired(createGeneratedSet(device,&create,nullptr,&generatedSet),"vkCreateIndirectExecutionSetEXT");
    }
    if(generatedPipelinesPublished!=generatedPipelineIndices.size()) {
        std::vector<VkWriteIndirectExecutionSetPipelineEXT> writes;
        for(const auto& entry:generatedPipelineIndices)if(entry.second>=generatedPipelinesPublished) {
            VkWriteIndirectExecutionSetPipelineEXT write{};write.sType=VK_STRUCTURE_TYPE_WRITE_INDIRECT_EXECUTION_SET_PIPELINE_EXT;
            write.index=entry.second;write.pipeline=entry.first;writes.push_back(write);
        }
        updateGeneratedSet(device,generatedSet,static_cast<std::uint32_t>(writes.size()),writes.data());
        generatedPipelinesPublished=generatedPipelineIndices.size();
        generatedRequirements.clear(); // Execution-set changes can change scratch requirements.
    }
    for(const auto id:preparedFrame.destinations) {
        const auto target=static_cast<std::size_t>(id);
        const auto& packets=targetDraws[target];const auto& selected=preparedTargetPipelines[target];
        for(std::size_t first=0;first<packets.size();) {
            const auto& start=*packets[first];
            const auto pipeline=generatedPipelineIndices.find(selected[first]);
            if(!start.gpuGenerated || pipeline==generatedPipelineIndices.end()) {first+=std::max(1u,start.nativeIndirectCount);continue;}
            GeneratedRange range;range.first=first;range.offset=generatedSequences.size();
            auto end=first;
            while(end<packets.size() && range.count<generatedProperties.maxIndirectSequenceCount) {
                const auto& batch=*packets[end];const auto selectedPipeline=generatedPipelineIndices.find(selected[end]);
                if(!batch.gpuGenerated || selectedPipeline==generatedPipelineIndices.end() || batch.texturePage!=start.texturePage ||
                    batch.nativeGpuPosition!=start.nativeGpuPosition ||
                    batch.residentGeometry!=start.residentGeometry || batch.residentIndices!=start.residentIndices)break;
                const auto count=std::min<std::uint32_t>(batch.nativeIndirectCount,properties.limits.maxDrawIndirectCount);
                Require(count && end+count<=packets.size(),"GPU command sequence lost its original indirect range");
                const auto address=indirectCommands.address+preparedFrame.indirectOffsets[target]+
                    static_cast<VkDeviceSize>(end)*sizeof(VkDrawIndexedIndirectCommand);
                generatedSequences.push_back({selectedPipeline->second,batch.lodScale,
                    {address,sizeof(VkDrawIndexedIndirectCommand),count}});
                ++range.count;range.maxDraws=std::max(range.maxDraws,count);end+=count;
            }
            range.last=end;
            if(range.count>=8)generatedRanges[target].push_back(range);
            else generatedSequences.resize(range.offset);
            Require(end>first,"GPU command partition made no progress");first=end;
        }
    }
    if(generatedSequences.empty())return;
    VkDeviceSize scratchBytes=0,maximumAlignment=1;
    std::uint32_t memoryTypes=UINT32_MAX;
    const auto align=[](VkDeviceSize value,VkDeviceSize alignment) {
        Require(alignment && value<=UINT64_MAX-(alignment-1),"GPU preprocess alignment overflow");
        return (value+alignment-1)/alignment*alignment;
    };
    const auto bound=[](std::uint32_t value,std::uint32_t maximum) {
        std::uint32_t result=1;while(result<value && result<=maximum/2)result*=2;
        return std::max(value,std::min(result,maximum));
    };
    for(auto& ranges:generatedRanges)for(auto& range:ranges) {
        const auto key=std::make_pair(bound(range.count,generatedProperties.maxIndirectSequenceCount),
            bound(range.maxDraws,properties.limits.maxDrawIndirectCount));
        if(static_cast<std::uint64_t>(key.first)*key.second>=0x1000000ull) {
            generatedSequences.clear();for(auto& list:generatedRanges)list.clear();return;
        }
        auto found=generatedRequirements.find(key);
        if(found==generatedRequirements.end()) {
            VkGeneratedCommandsMemoryRequirementsInfoEXT query{};
            query.sType=VK_STRUCTURE_TYPE_GENERATED_COMMANDS_MEMORY_REQUIREMENTS_INFO_EXT;
            query.indirectExecutionSet=generatedSet;query.indirectCommandsLayout=generatedLayout;
            query.maxSequenceCount=key.first;query.maxDrawCount=key.second;
            VkMemoryRequirements2 requirements{};requirements.sType=VK_STRUCTURE_TYPE_MEMORY_REQUIREMENTS_2;
            generatedMemoryRequirements(device,&query,&requirements);
            found=generatedRequirements.emplace(key,requirements.memoryRequirements).first;
        }
        const auto& requirement=found->second;
        range.scratchSize=requirement.size;
        if(requirement.size) {
            maximumAlignment=std::max(maximumAlignment,requirement.alignment);memoryTypes&=requirement.memoryTypeBits;
            range.scratchOffset=align(scratchBytes,requirement.alignment);
            Require(range.scratchOffset<=UINT64_MAX-requirement.size,"GPU preprocess size overflow");
            scratchBytes=range.scratchOffset+requirement.size;
        }
    }
    // A large preprocess requirement is a transport limitation, not a reason
    // to remove scene content or fail a device that has a correct direct path.
    if(scratchBytes>64u*1024u*1024u || (scratchBytes && !memoryTypes)) {
        generatedSequences.clear();for(auto& ranges:generatedRanges)ranges.clear();return;
    }
    if(scratchBytes && (generatedScratch.size<scratchBytes+maximumAlignment ||
        generatedScratch.memoryType==UINT32_MAX || !(memoryTypes&(1u<<generatedScratch.memoryType)))) {
        Destroy(generatedScratch);
        CreateBuffer(generatedScratch,scratchBytes+maximumAlignment,
            static_cast<VkBufferUsageFlags>(VK_BUFFER_USAGE_2_PREPROCESS_BUFFER_BIT_EXT),VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT,false,memoryTypes);
    }
    if(scratchBytes) {
        const auto base=align(generatedScratch.address,maximumAlignment)-generatedScratch.address;
        for(auto& ranges:generatedRanges)for(auto& range:ranges)if(range.scratchSize)range.scratchOffset+=base;
    }
    UploadDrawData(generatedStream,generatedStaging,generatedSequences.data(),
        generatedSequences.size()*sizeof(GeneratedSequence),UINT64_MAX,VK_BUFFER_USAGE_INDIRECT_BUFFER_BIT,
        VK_ACCESS_COMMAND_PREPROCESS_READ_BIT_EXT,VK_PIPELINE_STAGE_COMMAND_PREPROCESS_BIT_EXT,"gpu-command-stream",&generatedUploadCache);
    // All command preparation runs before render passes. The GPU can prepare
    // later draw ranges without an implicit preprocess stall inside a pass.
    for(std::size_t target=0;target<generatedRanges.size();++target)
        for(const auto& range:generatedRanges[target])RecordGeneratedCommands(target,range,true);
    VkMemoryBarrier ready{};ready.sType=VK_STRUCTURE_TYPE_MEMORY_BARRIER;
    ready.srcAccessMask=VK_ACCESS_COMMAND_PREPROCESS_WRITE_BIT_EXT;ready.dstAccessMask=VK_ACCESS_INDIRECT_COMMAND_READ_BIT;
    vkCmdPipelineBarrier(commands,VK_PIPELINE_STAGE_COMMAND_PREPROCESS_BIT_EXT,VK_PIPELINE_STAGE_DRAW_INDIRECT_BIT,
        0,1,&ready,0,nullptr,0,nullptr);
}

void EcstasyVulkanDevice::Storage::RecordGeneratedCommands(std::size_t target,const GeneratedRange& range,bool preprocess)
{
    const auto& batch=*targetDraws[target][range.first];
    const auto vertex=batch.residentGeometry?residentVertices.buffer:vertices.buffer;
    const auto index=batch.residentIndices?residentIndices.buffer:indices.buffer;
    const VkDeviceSize zero=0;
    vkCmdBindPipeline(commands,VK_PIPELINE_BIND_POINT_GRAPHICS,generatedInitialPipeline);
    vkCmdBindVertexBuffers(commands,0,1,&vertex,&zero);vkCmdBindIndexBuffer(commands,index,0,VK_INDEX_TYPE_UINT32);
    const auto descriptor=texturePages[batch.texturePage].descriptor;
    const VkDescriptorSet sets[]={batch.sampledTarget<0 ? textures.at(batch.texture).descriptor:
        batch.sampledPreviousFrame ? renderedTargets.at(batch.sampledTarget).previousDescriptor:renderedTargets.at(batch.sampledTarget).descriptor,
        frameDescriptor,descriptor};
    vkCmdBindDescriptorSets(commands,VK_PIPELINE_BIND_POINT_GRAPHICS,pipelineLayout,0,3,sets,0,nullptr);
    VkNativeDrawPush push{};push.nativePositionMode=options.compactInstanceRecords ? 3:2;
    if(options.streamLodBias)push.nativePositionMode|=4;
    if(batch.nativeGpuPosition&8)push.nativePositionMode|=8;
    vkCmdPushConstants(commands,pipelineLayout,VK_SHADER_STAGE_VERTEX_BIT|VK_SHADER_STAGE_FRAGMENT_BIT,0,sizeof(push),&push);
    VkGeneratedCommandsInfoEXT info{};info.sType=VK_STRUCTURE_TYPE_GENERATED_COMMANDS_INFO_EXT;
    info.shaderStages=VK_SHADER_STAGE_VERTEX_BIT|VK_SHADER_STAGE_FRAGMENT_BIT;
    info.indirectExecutionSet=generatedSet;info.indirectCommandsLayout=generatedLayout;
    info.indirectAddress=generatedStream.address+range.offset*sizeof(GeneratedSequence);
    info.indirectAddressSize=range.count*sizeof(GeneratedSequence);
    if(range.scratchSize) {info.preprocessAddress=generatedScratch.address+range.scratchOffset;info.preprocessSize=range.scratchSize;}
    info.maxSequenceCount=range.count;info.maxDrawCount=range.maxDraws;
    if(preprocess) {preprocessGeneratedCommands(commands,&info,commands);return;}
    executeGeneratedCommands(commands,VK_TRUE,&info);
    ++statistics.generatedCommandCalls;statistics.generatedDrawSequences+=range.count;
}

bool EcstasyVulkanDevice::Storage::PlanDraws()
{
    const auto& destinations=preparedFrame.destinations;
    for(auto& list:targetDraws)list.clear();
    for(auto& list:targetDependencies)list.clear();
    targetDepthCanBeDiscarded.fill(true);
    targetNativeDraws.fill(0);
    for(auto& batch:gatheredBatches) {
        Require(batch.target>=0 && batch.target<static_cast<std::int32_t>(targetDraws.size()),
            "Vulkan draw has an invalid target owner");
        const auto target=static_cast<std::size_t>(batch.target);
        targetDraws[target].push_back(&batch);
        if(!nativeMultiDraw && !batch.sourceViewportClear)++targetNativeDraws[target];
        if(batch.feedbackGroup || batch.textureFunction==5 || batch.textureFunction==6 || batch.textureFunction==8)
            targetDepthCanBeDiscarded[target]=false;
        if(batch.sampledTarget>=0 && !batch.sampledPreviousFrame &&
            destinations.count(batch.sampledTarget)) {
            auto& dependencies=targetDependencies[static_cast<std::size_t>(batch.target)];
            if(std::find(dependencies.begin(),dependencies.end(),batch.sampledTarget)==dependencies.end())
                dependencies.push_back(batch.sampledTarget);
        }
    }
    bool hasIndirectDraws=false;
    for(auto& page:texturePages) {page.used=false;page.images.clear();}
    if(batchTextureCapacity)batchTextureSlots.assign(textures.size(),TextureSlot{});
    std::array<bool,15> generatedTargets{};
    if(nativeGeneratedCommands) {
        std::array<std::uint32_t,15> transitions{};
        const auto eligible=[](const VkDrawBatch& batch) {
            return batch.indexed && batch.nativeGpuPosition && batch.depth && !batch.postProcess && !batch.feedbackGroup &&
                batch.textureFunction>=0 && batch.textureFunction<4 && !batch.screenLinearColor && !batch.untextured;
        };
        for(std::size_t target=0;target<targetDraws.size();++target) {
            const VkDrawBatch* previous=nullptr;
            for(const auto* batch:targetDraws[target]) {
                if(!eligible(*batch)) {previous=nullptr;continue;}
                if(!previous || !batch->SameDrawState(*previous,true))++transitions[target];
                previous=batch;
            }
            // Execution-set initial state must be compatible with the pass.
            // Auxiliary targets can use different sample counts; keep them
            // on their established MDI path rather than sharing this set.
            generatedTargets[target]=target==0 && transitions[target]>=256;
        }
        batchTargetSlots.fill(TextureSlot{});
        std::uint32_t pageIndex=0;
        std::array<std::uint32_t,10> lastRaster{};std::uint16_t lastRasterIndex=UINT16_MAX;
        for(auto& batch:gatheredBatches) {
            if(!generatedTargets[static_cast<std::size_t>(batch.target)] || !eligible(batch))continue;
            std::array<std::uint32_t,10> raster{};
            std::memcpy(raster.data(),&batch.viewport,sizeof(batch.viewport));
            std::memcpy(raster.data()+6,&batch.scissor,sizeof(batch.scissor));
            if(lastRasterIndex==UINT16_MAX || raster!=lastRaster) {
                auto found=generatedRasterStates.find(raster);
                if(found==generatedRasterStates.end()) {
                    if(generatedRasterStates.size()>=32)continue;
                    found=generatedRasterStates.emplace(raster,static_cast<std::uint16_t>(generatedRasterStates.size())).first;
                }
                lastRaster=raster;lastRasterIndex=found->second;
            }
            batch.generatedRaster=lastRasterIndex;
            if(texturePages.size()<=pageIndex)texturePages.emplace_back();
            const auto add=[&] {return batch.sampledTarget<0 ? AddBatchTexture(pageIndex,batch.texture):AddBatchTarget(pageIndex,batch);};
            auto texture=add();
            if(texture==VkDrawBatch::NoTexturePage) {
                ++pageIndex;if(texturePages.size()<=pageIndex)texturePages.emplace_back();texture=add();
            }
            Require(texture!=VkDrawBatch::NoTexturePage,"Native GPU material palette has no room for one image");
            batch.texturePage=pageIndex;batch.nativeTransformIndex=texture;batch.gpuGenerated=true;
            texturePages[pageIndex].used=true;
        }
    }
    if(nativeMultiDraw) {
        const bool retainCommands=retainFrameDrawCommands;
        // The conservative worst case includes every possible six-vec4
        // record. Oversized frames keep the full SSBO mip lane; content is
        // never clipped to fit a packed address.
        const bool packedAddressFits=gatheredGlyphBounds.size()<0x1000000u &&
            gatheredBatches.size()<=(0xffffffu-gatheredGlyphBounds.size())/6;
        if(!packedAddressFits)for(auto& batch:gatheredBatches)batch.nativeGpuPosition&=static_cast<std::uint8_t>(~8u);
        // The frame SSBO supplies per-subdraw data without touching resident
        // geometry. Reuse the previous exact transform in constant time.
        const auto maxTableEntries=std::min<std::size_t>(UINT32_MAX,
            properties.limits.maxStorageBufferRange/sizeof(gatheredGlyphBounds[0]));
        NativeInstanceRecordCache::Key lastTransformKey{};
        std::uint32_t lastTransformIndex=UINT32_MAX;
        struct TransformInput {
            const std::array<float,16>* matrix{};
            std::array<float,4> clip{};
            float q{},lod{};
            std::uint32_t shading{},texture{},record{};
        };
        // Sealed frame transforms are immutable. This short frame-local
        // identity probe avoids copying/hashing the same 16 floats per strip;
        // unequal identities still use the complete exact-value lookup.
        std::array<TransformInput,512> transformInputs{};
        instanceRecordCache.Begin(gatheredBatches.size());
        if(options.compactInstanceRecords) {
            modelRecordCache.Begin(gatheredBatches.size());compactRecordCache.Begin(gatheredBatches.size());
        }
        struct ModelInput {
            const std::array<float,16>* matrix;
            std::array<float,4> clip;
            std::uint32_t record;
        };
        std::array<ModelInput,512> modelInputs;
        if(options.compactInstanceRecords)modelInputs.fill(ModelInput{});
        const auto captureTransform=[&](const VkDrawBatch& batch,std::uint32_t textureIndex) {
            const auto drawLodBias=options.streamLodBias && !(batch.nativeGpuPosition&8) ? batch.nativeLodBias:0.0f;
            const auto identity=reinterpret_cast<std::uintptr_t>(batch.nativeLocalToClip);
            auto& input=transformInputs[((identity>>4)^(identity>>16)^
                (std::size_t(batch.nativeShadingIndex)*0x9e3779b9u)^textureIndex)&(transformInputs.size()-1)];
            if(retainCommands && input.matrix==batch.nativeLocalToClip && input.matrix && input.shading==batch.nativeShadingIndex &&
                input.texture==textureIndex && !std::memcmp(&input.q,&batch.nativeTextureQScale,sizeof(input.q)) &&
                !std::memcmp(&input.lod,&drawLodBias,sizeof(input.lod)) &&
                !std::memcmp(input.clip.data(),batch.nativeClipMapping.data(),sizeof(input.clip))) {
                ++statistics.instanceRecordCacheHits;
                if(input.record!=lastTransformIndex)++statistics.instanceNonconsecutiveHits;
                return input.record;
            }
            const auto remember=[&](std::uint32_t record) {
                if(retainCommands)input={batch.nativeLocalToClip,batch.nativeClipMapping,batch.nativeTextureQScale,drawLodBias,
                    batch.nativeShadingIndex,textureIndex,record};return record;
            };
            if(options.compactInstanceRecords) {
                // A model/view transform is independent of its textures and
                // lighting. One exact GPU record serves every strip using it.
                auto& model=modelInputs[((identity>>4)^(identity>>16))&(modelInputs.size()-1)];
                std::uint32_t modelIndex=UINT32_MAX;
                if(model.matrix==batch.nativeLocalToClip && model.matrix &&
                    !std::memcmp(model.clip.data(),batch.nativeClipMapping.data(),sizeof(model.clip)))modelIndex=model.record;
                else {
                    NativeInstanceRecordCache::Key key{};
                    std::memcpy(key.data(),batch.nativeLocalToClip->data(),sizeof(*batch.nativeLocalToClip));
                    std::memcpy(key.data()+16,batch.nativeClipMapping.data(),sizeof(batch.nativeClipMapping));
                    const auto probe=modelRecordCache.Find(key);
                    modelIndex=probe.record;
                    if(modelIndex==NativeInstanceRecordCache::Missing) {
                        modelIndex=static_cast<std::uint32_t>(gatheredGlyphBounds.size());
                        for(std::size_t column=0;column<4;++column) {
                            std::array<float,4> value{};
                            std::copy_n(batch.nativeLocalToClip->data()+column*4,4,value.data());
                            gatheredGlyphBounds.push_back(value);
                        }
                        gatheredGlyphBounds.push_back(batch.nativeClipMapping);
                        modelRecordCache.Insert(probe,key,modelIndex);++statistics.sharedTransformRecords;
                    }
                    model={batch.nativeLocalToClip,batch.nativeClipMapping,modelIndex};
                }
                NativeExactRecordCache<4>::Key key{{modelIndex,batch.nativeShadingIndex,textureIndex,0}};
                const auto mipK=static_cast<std::int32_t>(drawLodBias*16.0f);
                Require(textureIndex<1024 && mipK>=-2048 && mipK<=2047,"Native draw mip/texture packing exceeds authored range");
                key[2]|=(static_cast<std::uint32_t>(mipK)&4095u)<<10;
                std::memcpy(&key[3],&batch.nativeTextureQScale,sizeof(float));
                const auto probe=compactRecordCache.Find(key);
                if(probe.record!=NativeExactRecordCache<4>::Missing) {
                    ++statistics.instanceRecordCacheHits;++statistics.instanceNonconsecutiveHits;
                    lastTransformIndex=probe.record;return remember(probe.record);
                }
                const auto first=static_cast<std::uint32_t>(gatheredGlyphBounds.size());
                std::array<float,4> record{};std::memcpy(record.data(),key.data(),sizeof(record));
                gatheredGlyphBounds.push_back(record);compactRecordCache.Insert(probe,key,first);
                ++statistics.instanceRecords;lastTransformIndex=first;return remember(first);
            }
            NativeInstanceRecordCache::Key key{};
            std::memcpy(key.data(),batch.nativeLocalToClip->data(),sizeof(*batch.nativeLocalToClip));
            std::memcpy(key.data()+16,batch.nativeClipMapping.data(),sizeof(batch.nativeClipMapping));
            std::memcpy(key.data()+20,&batch.nativeTextureQScale,sizeof(float));
            key[21]=batch.nativeShadingIndex;
            key[22]=textureIndex;
            std::memcpy(key.data()+23,&drawLodBias,sizeof(float));
            if(lastTransformIndex!=UINT32_MAX && key==lastTransformKey) {
                ++statistics.instanceRecordCacheHits;return remember(lastTransformIndex);
            }
            const auto cached=instanceRecordCache.Find(key);
            if(cached.record!=NativeInstanceRecordCache::Missing) {
                lastTransformKey=key;lastTransformIndex=cached.record;
                ++statistics.instanceNonconsecutiveHits;
                ++statistics.instanceRecordCacheHits;return remember(cached.record);
            }
            const auto first=static_cast<std::uint32_t>(gatheredGlyphBounds.size());
            for(std::size_t column=0;column<4;++column) {
                std::array<float,4> value{};
                std::copy_n(batch.nativeLocalToClip->data()+column*4,4,value.data());
                gatheredGlyphBounds.push_back(value);
            }
            gatheredGlyphBounds.push_back(batch.nativeClipMapping);
            std::array<float,4> parameters{{batch.nativeTextureQScale,0,0,0}};
            std::memcpy(&parameters[1],&batch.nativeShadingIndex,sizeof(batch.nativeShadingIndex));
            std::memcpy(&parameters[2],&textureIndex,sizeof(textureIndex));
            parameters[3]=drawLodBias;
            gatheredGlyphBounds.push_back(parameters);
            instanceRecordCache.Insert(cached,key,first);++statistics.instanceRecords;
            lastTransformKey=key;lastTransformIndex=first;return remember(first);
        };
        std::uint32_t activeTexturePage=0;
        for(std::size_t target=0;target<targetDraws.size();++target) {
            auto& packets=targetDraws[target];
            auto& drawCount=targetNativeDraws[target];
            for(std::size_t first=0;first<packets.size();) {
                const auto& candidate=*packets[first];
                std::size_t end=first+1;
                if(candidate.sourceViewportClear) {first=end;continue;}
                if(candidate.gpuGenerated) {
                    const auto available=gatheredGlyphBounds.size()<maxTableEntries ?
                        (maxTableEntries-gatheredGlyphBounds.size())/6:0u;
                    const auto limit=std::min<std::size_t>({packets.size(),first+std::max<std::size_t>(1,available),
                        first+properties.limits.maxDrawIndirectCount});
                    while(end<limit && packets[end]->gpuGenerated && packets[end]->texturePage==candidate.texturePage &&
                        packets[end]->SameDrawState(candidate,true))++end;
                    Require(available>=end-first,"GPU command transform table exceeded its physical range");
                    for(auto index=first;index<end;++index) {
                        auto& batch=*packets[index];const auto texture=batch.nativeTransformIndex;
                        batch.nativeTransformIndex=captureTransform(batch,texture);
                        batch.nativeIndirectCount=static_cast<std::uint32_t>(end-index);
                    }
                    hasIndirectDraws=true;++drawCount;first=end;continue;
                }
                if(!candidate.indexed || !candidate.depth || candidate.postProcess ||
                    candidate.feedbackGroup || candidate.textureFunction>=4) {
                    ++drawCount;
                    first=end;
                    continue;
                }

                // Keep blend, depth, pipeline, buffers, viewport and relative
                // order exact. Only ordinary textures can vary within a run.
                const bool canIndexTextures=batchTextureCapacity && candidate.nativeGpuPosition &&
                    candidate.sampledTarget<0 && !candidate.screenLinearColor && !candidate.untextured;
                // A table draw needs another pipeline variant and a table
                // binding. Use it only when a run eliminates several original
                // draws. Short mixed runs keep the already resident path.
                constexpr std::size_t minimumTextureChanges=3;
                std::size_t textureChanges=0,firstTextureChange=0;
                auto previousTexture=candidate.texture;
                const auto transformsRemaining=gatheredGlyphBounds.size()<maxTableEntries ?
                    (maxTableEntries-gatheredGlyphBounds.size())/6:0u;
                const auto scanEnd=candidate.nativeGpuPosition ?
                    first+std::min(packets.size()-first,std::max<std::size_t>(1,transformsRemaining)):packets.size();
                while(end<scanEnd && packets[end]->SameDrawState(candidate,canIndexTextures)) {
                    const auto texture=packets[end]->texture;
                    if(texture!=previousTexture) {
                        if(textureChanges==0)firstTextureChange=end;
                        ++textureChanges;previousTexture=texture;
                    }
                    ++end;
                }
                bool mixedTextures=textureChanges>=minimumTextureChanges;
                if(mixedTextures) {
                    if(texturePages.empty())texturePages.emplace_back();
                    if(AddBatchTexture(activeTexturePage,candidate.texture)==VkDrawBatch::NoTexturePage) {
                        ++activeTexturePage;
                        if(texturePages.size()==activeTexturePage)texturePages.emplace_back();
                        (void)AddBatchTexture(activeTexturePage,candidate.texture);
                    }
                    textureChanges=0;previousTexture=candidate.texture;
                    auto index=first+1;
                    for(;index<end;++index) {
                        const auto texture=packets[index]->texture;
                        if(AddBatchTexture(activeTexturePage,texture)==VkDrawBatch::NoTexturePage)break;
                        if(texture!=previousTexture) {
                            ++textureChanges;previousTexture=texture;
                        }
                    }
                    mixedTextures=textureChanges>=minimumTextureChanges;
                    end=index;
                }
                if(!mixedTextures && firstTextureChange)
                    end=std::min(end,firstTextureChange);

                if(end>first+1) {
                    hasIndirectDraws=true;
                    if(mixedTextures)texturePages[activeTexturePage].used=true;
                    for(std::size_t index=first;index<end;++index) {
                        auto& batch=*packets[index];
                        std::uint32_t textureIndex=0;
                        if(mixedTextures) {
                            batch.texturePage=activeTexturePage;
                            textureIndex=batchTextureSlots[batch.texture].first;
                        }
                        if(batch.nativeGpuPosition)batch.nativeTransformIndex=captureTransform(batch,textureIndex);
                        batch.nativeIndirectCount=static_cast<std::uint32_t>(end-index);
                    }
                }
                const auto count=end-first;
                const auto limit=properties.limits.maxDrawIndirectCount;
                drawCount+=count/limit+(count%limit!=0);
                first=end;
            }
            if(retainCommands && drawCount>=128)for(auto* packet:packets) {
                if(!packet->nativeGpuPosition || packet->nativeIndirectCount ||
                    gatheredGlyphBounds.size()+6>maxTableEntries)continue;
                // Only passes that actually use retained secondaries need
                // singleton instance records. Small/one-CPU passes keep their
                // original push-constant path and avoid indirect-call overhead.
                packet->nativeTransformIndex=captureTransform(*packet,0);
                packet->nativeIndirectCount=1;hasIndirectDraws=true;
            }
        }
    }
    if(hasIndirectDraws) {
        auto& indirectOffsets=preparedFrame.indirectOffsets;
        nativeDrawCommands.clear();nativeDrawCommands.reserve(gatheredBatches.size());
        for(std::size_t targetIndex=0;targetIndex<targetDraws.size();++targetIndex) {
            indirectOffsets[targetIndex]=static_cast<VkDeviceSize>(nativeDrawCommands.size())*sizeof(VkDrawIndexedIndirectCommand);
            for(const auto* packet:targetDraws[targetIndex]) {
                auto drawInstance=packet->nativeTransformIndex;
                if(packet->nativeGpuPosition&8) {
                    Require(drawInstance<=0xffffffu,"Packed native draw offset lost its checked frame bound");
                    drawInstance|=static_cast<std::uint32_t>(packet->nativeLodBias*16.0f)<<24;
                }
                nativeDrawCommands.push_back({packet->count,1,packet->first,0,drawInstance});
            }
        }
    }
    return hasIndirectDraws;
}

void EcstasyVulkanDevice::Storage::PrepareDrawPipelines(const VkFogDepthPlan& mainFogPlan)
{
    // Pipeline handles own no per-frame descriptors or mapped buffers.
    // Select them while the preceding submission can still be in use.
    struct RetirePending {
        Storage& owner;
        ~RetirePending() {
            for(auto& pending:owner.pendingPipelines)
                if(pending.result)vkDestroyPipeline(owner.device,pending.result,nullptr);
            owner.pendingPipelines.clear();owner.pendingPipelineIndices.clear();owner.pipelineFixups.clear();
        }
    } retire{*this};
    Require(pendingPipelines.empty() && pendingPipelineIndices.empty() && pipelineFixups.empty(),
        "Pipeline preparation retained an expired scene borrow");
    const auto resolve=[&](const VkDrawBatch& batch,bool samplingDepth,std::size_t& pendingIndex) {
        const auto state=DescribePipeline(batch,samplingDepth);
        if(const auto ready=CachedPipeline(state.key)) {pendingIndex=SIZE_MAX;return ready;}
        const auto known=pendingPipelineIndices.find(state.key);
        if(known!=pendingPipelineIndices.end())pendingIndex=known->second;
        else {
            pendingIndex=pendingPipelines.size();
            PendingPipeline pending;pending.state=state;pending.batch=batch;pending.samplingDepth=samplingDepth;
            pendingPipelines.push_back(std::move(pending));
            pendingPipelineIndices.emplace(state.key,pendingIndex);
        }
        return VkPipeline{VK_NULL_HANDLE};
    };
    for(const auto id:preparedFrame.destinations) {
        const auto index=static_cast<std::size_t>(id);
        const auto& packets=targetDraws[index];
        auto& prepared=preparedTargetPipelines[index];
        prepared.clear();
        prepared.reserve(packets.size());
        bool previousSamplesDepth=false;
        std::size_t previousPending=SIZE_MAX;
        for(std::size_t packet=0;packet<packets.size();++packet) {
            const auto& batch=*packets[packet];
            if(batch.sourceViewportClear) {
                prepared.push_back(VK_NULL_HANDLE);previousSamplesDepth=false;previousPending=SIZE_MAX;continue;
            }
            const bool samplesDepth=id==0 && mainFogPlan.present && mainFogPlan.direct &&
                packet>=mainFogPlan.first && packet<=mainFogPlan.last;
            const bool previous=packet && packets[packet-1]->nativeIndirectCount>1 && samplesDepth==previousSamplesDepth;
            std::size_t pendingIndex=previousPending;
            const auto pipeline=previous?prepared.back():resolve(batch,samplesDepth,pendingIndex);
            prepared.push_back(pipeline);
            if(!pipeline)pipelineFixups.push_back({&prepared.back(),pendingIndex});
            previousSamplesDepth=samplesDepth;previousPending=pendingIndex;
            if(batch.textureFunction==8) {
                VkDrawBatch tap;tap.target=-1;tap.blend=0x01020200u;tap.depth=tap.depthWrite=false;
                tap.textureFunction=7;tap.postProcess=true;
                std::size_t unused=SIZE_MAX;(void)resolve(tap,false,unused);
            }
        }
    }
    if(pendingPipelines.empty())return;
    const auto started=std::chrono::steady_clock::now();
    // The cache was created with flags=0: Vulkan internally synchronizes
    // concurrent vkCreateGraphicsPipelines access. Each worker owns only
    // one output handle; the source key/cache maps stay on this owner.
    RunNativeSceneJobs(pendingPipelines.size(),[&](std::size_t index) {
        auto& pending=pendingPipelines[index];pending.compiler=std::this_thread::get_id();
        pending.result=CreatePipeline(pending.batch,pending.samplingDepth,pending.state);
    },options.parallelPipelineCompilation?2:SIZE_MAX);
    std::set<std::thread::id> compilers;
    for(auto& pending:pendingPipelines) {
        Require(pending.result!=VK_NULL_HANDLE,"Native pipeline worker did not publish its compiled state");
        const auto inserted=pipelines.emplace(pending.state.key,pending.result);
        Require(inserted.second,"Native pipeline state acquired a duplicate publishing owner");
        pending.result=VK_NULL_HANDLE;++statistics.pipelineCreations;compilers.insert(pending.compiler);
    }
    for(const auto& fixup:pipelineFixups) {
        Require(fixup.pending<pendingPipelines.size(),"Native pipeline fixup lost its compiled state");
        *fixup.destination=pipelines.at(pendingPipelines[fixup.pending].state.key);
    }
    const auto elapsed=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-started).count();
    statistics.pipelineBuildMilliseconds+=elapsed;
    statistics.pipelineCompilerThreads=std::max(statistics.pipelineCompilerThreads,static_cast<std::uint32_t>(compilers.size()));
    char detail[144]{};
    std::snprintf(detail,sizeof(detail),"count=%zu compiler_threads=%zu wall_ms=%.3f parallel=%u",
        pendingPipelines.size(),compilers.size(),elapsed,options.parallelPipelineCompilation?1u:0u);
    platform::RecordSessionEvent("renderer.pipeline_build",detail);
}

} // namespace hp2
#endif // HP2_ENABLE_VULKAN
