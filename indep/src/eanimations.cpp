#include "indep/inc/Ecstasy.hpp"
#include "indep/inc/AnimatedDriver.hpp"
#include "bware/inc/bMath.hpp"
#include "indep/inc/eMath.hpp"
#include "bware/inc/bWare.hpp"

#include <math.h>
#include <string.h>
#include <cstring>
#include <cmath>
#include <algorithm>

void carReplayAnimationRegistryInitialize(CarReplayAnimationRegistry* registry)
{
    if (registry) memset(registry, 0, sizeof(*registry));
}

int32_t carReplayAnimationInitialize(CarReplayAnimationRegistry* registry,
    CarReplayAnimationController* controller, const EditorMarkerModel* model)
{
    if (!registry || !controller) return 0;
    /* PAL1A67F8 appends to the actual instance list. The model reference is
     * the native borrowed projection of its initialized eModel subobject. */
    memset(controller, 0, sizeof(*controller));
    controller->catalogue = &registry->root;
    controller->model = model;
    controller->blend = 1.0f;
    controller->registry = registry;
    controller->previous = registry->last;
    if (registry->last) registry->last->next = controller;
    else registry->first = controller;
    registry->last = controller;
    return 1;
}

int32_t carReplayAnimationUnregisterController(CarReplayAnimationController* controller)
{
    if (!controller || !controller->registry) return 0;
    CarReplayAnimationRegistry* registry = controller->registry;
    if (controller->previous) controller->previous->next = controller->next;
    else registry->first = controller->next;
    if (controller->next) controller->next->previous = controller->previous;
    else registry->last = controller->previous;
    controller->registry = NULL;
    controller->next = NULL;
    controller->previous = NULL;
    return 1;
}

void carReplayAnimationReconnect(CarReplayAnimationController* controller)
{
    if (controller->primaryKey)
        controller->primary = carReplayAnimationFind(controller->catalogue,
            controller->primaryKey);
    if (controller->secondaryKey)
        controller->secondary = carReplayAnimationFind(controller->catalogue,
            controller->secondaryKey);
}

void carReplayAnimationReconnectAll(CarReplayAnimationRegistry* registry)
{
    for (CarReplayAnimationController* controller = registry->first;
            controller; controller = controller->next) {
        carReplayAnimationReconnect(controller);
    }
}

void carReplayAnimationResourceEndFixup(CarReplayAnimationRegistry* registry)
{
    /* Actual resource-end phase103FC0..103FD4. Unload first removes the
     * catalogue, then this phase rebinds every live cache before storage dies. */
    if (registry && registry->reconnectRequired) {
        carReplayAnimationReconnectAll(registry);
        registry->reconnectRequired = 0;
    }
}

void carReplayAnimationBounds(const CarReplayAnimationController* controller,float minimum[4],float maximum[4])
{
    if (!controller->primary) return;
    vectorBoundsFromPoint3(minimum,maximum,controller->primary->minimum);
    vectorBoundsExpandPoint3(minimum,maximum,controller->primary->maximum);
    if (controller->secondary) {
        vectorBoundsExpandPoint3(minimum,maximum,controller->secondary->minimum);
        vectorBoundsExpandPoint3(minimum,maximum,controller->secondary->maximum);
    }
    float modelMinimum[3]={0},modelMaximum[3]={0};
    if (controller->model) editorMarkerModelBounds(controller->model,modelMinimum,modelMaximum);
    float extent=fmaxf(fabsf(modelMinimum[0]),fabsf(modelMinimum[1]));
    extent=fmaxf(extent,fabsf(modelMinimum[2]));
    extent=fmaxf(extent,fabsf(modelMaximum[0]));
    extent=fmaxf(extent,fabsf(modelMaximum[1]));
    extent=fmaxf(extent,fabsf(modelMaximum[2]));
    for (int axis=0;axis<3;++axis) { minimum[axis]-=extent;maximum[axis]+=extent; }
}

namespace hp2 {
// PAL1A6E9C compares this signed bone index after the parent multiply;
// 3110D0 supplies one independent multiplier for each basis column.
std::int32_t nBoneScale=-1;
float vBoneScale[4]{};

struct DriverPoseCache::Storage {
    std::array<std::uint8_t,CAR_DRIVER_VISUAL_BONE_COUNT*96> source{};
    std::array<std::int16_t,CAR_DRIVER_VISUAL_BONE_COUNT> parents{};
    std::array<std::uint8_t,CAR_DRIVER_VISUAL_BONE_COUNT> order{};
    std::array<std::array<float,4>,CAR_DRIVER_VISUAL_BONE_COUNT> rotations{};
    std::array<std::array<float,16>,CAR_DRIVER_VISUAL_BONE_COUNT> local{},world{};
    std::vector<std::array<float,16>> matrices;
    std::array<float,3> scale{};
    std::int32_t scaleBone{-1};
    std::size_t count{};
    bool skeletonValid{},poseValid{};
};

DriverPoseCache::DriverPoseCache() noexcept=default;
DriverPoseCache::~DriverPoseCache()=default;
DriverPoseCache::DriverPoseCache(DriverPoseCache&&) noexcept=default;
DriverPoseCache& DriverPoseCache::operator=(DriverPoseCache&&) noexcept=default;

const std::vector<std::array<float,16>>& DriverPoseCache::Prepare(
    const EditorMarkerAnimationTree& tree,const float rotations[][4],std::size_t rotationCount)
{
    Require(tree.nodeCount>0 && tree.nodeCount<=CAR_DRIVER_VISUAL_BONE_COUNT && rotations &&
        static_cast<std::size_t>(tree.nodeCount)<=rotationCount && tree.authoredNodes &&
        static_cast<std::size_t>(tree.nodeCount)<=tree.authoredBytes/96,
        "Animation pose lacks its authored skeleton or quaternion table");
    if(!storage_)storage_=std::make_unique<Storage>();
    auto& cache=*storage_;const auto count=static_cast<std::size_t>(tree.nodeCount);
    if(!cache.skeletonValid || cache.count!=count ||
        std::memcmp(cache.source.data(),tree.authoredNodes,count*96)) {
        std::array<std::uint8_t,CAR_DRIVER_VISUAL_BONE_COUNT> visited{},order{};
        std::array<std::int16_t,CAR_DRIVER_VISUAL_BONE_COUNT> parents{};
        std::size_t ordered=0;
        const auto visit=[&](const auto& self,std::size_t index,std::int16_t parent)->void {
            Require(index<count && !visited[index],"Animation hierarchy has an invalid or repeated bone");
            visited[index]=1;order[ordered++]=static_cast<std::uint8_t>(index);parents[index]=parent;
            std::int8_t child;std::memcpy(&child,tree.authoredNodes+index*96+0x4e,1);
            while(child) {
                Require(child>0 && static_cast<std::size_t>(child)<count,
                    "Animation child index exceeds its authored tree");
                self(self,static_cast<std::size_t>(child),static_cast<std::int16_t>(index));
                std::memcpy(&child,tree.authoredNodes+static_cast<std::size_t>(child)*96+0x4f,1);
            }
        };
        visit(visit,0,-1);
        Require(ordered==count,"Animation tree contains a bone outside its root hierarchy");
        // Publish the plan only after the complete current hierarchy passes.
        // No borrowed resource pointer survives this call.
        cache.order=order;cache.parents=parents;cache.count=count;
        std::memcpy(cache.source.data(),tree.authoredNodes,count*96);
        cache.skeletonValid=true;cache.poseValid=false;++work_.skeletonPlans;
    }
    std::array<float,3> scale;std::memcpy(scale.data(),vBoneScale,sizeof(scale));
    const auto scaled=nBoneScale;
    bool finite=true;
    for(std::size_t index=0;index<count;++index)
        for(std::size_t lane=0;lane<4;++lane)finite&=std::isfinite(rotations[index][lane]);
    if(scaled>=0 && static_cast<std::size_t>(scaled)<count)
        for(const auto value:scale)finite&=std::isfinite(value);
    if(!finite)cache.poseValid=false;
    const bool scaleChanged=cache.scaleBone!=scaled || std::memcmp(cache.scale.data(),scale.data(),sizeof(scale));
    std::array<std::uint8_t,CAR_DRIVER_VISUAL_BONE_COUNT> dirty{};
    float identity[16];eIdentity(identity);
    cache.matrices.resize(count);
    for(std::size_t ordinal=0;ordinal<count;++ordinal) {
        const auto index=cache.order[ordinal];const auto parent=cache.parents[index];
        const bool localChanged=!cache.poseValid ||
            std::memcmp(cache.rotations[index].data(),rotations[index],4*sizeof(float));
        if(localChanged) {
            vectorQuaternionToMatrix(rotations[index],cache.local[index].data());
            for(std::size_t axis=0;axis<3;++axis)
                std::memcpy(&cache.local[index][12+axis],cache.source.data()+index*96+0x40+axis*4,sizeof(float));
            std::memcpy(cache.rotations[index].data(),rotations[index],4*sizeof(float));
            ++work_.quaternionMatrices;
        }
        dirty[index]=localChanged || (parent>=0 && dirty[static_cast<std::size_t>(parent)]) ||
            (scaleChanged && (index==cache.scaleBone || index==scaled));
        if(!dirty[index])continue;
        auto& matrix=cache.world[index];matrix=cache.local[index];
        eMulMatrix(matrix.data(),matrix.data(),parent>=0 ? cache.world[static_cast<std::size_t>(parent)].data():identity);
        if(scaled>=0 && index==scaled)
            for(std::size_t column=0;column<3;++column)
                for(std::size_t row=0;row<4;++row)matrix[column*4+row]*=scale[column];
        ++work_.parentMatrices;
    }
    for(std::size_t index=0;index<count;++index)if(dirty[index]) {
        float inverseBind[16];std::memcpy(inverseBind,cache.source.data()+index*96,sizeof(inverseBind));
        auto& matrix=cache.matrices[index];matrix=cache.world[index];
        // Preserve the original aliasing and multiplication order exactly.
        eMulMatrix(matrix.data(),inverseBind,matrix.data());++work_.inverseBindMatrices;
        for(const auto value:matrix)finite&=std::isfinite(value);
    }
    cache.scaleBone=scaled;cache.scale=scale;cache.poseValid=finite;
    return cache.matrices;
}

static std::size_t renderPosedAnimation(CarReplayAnimationController& animation,
    const float localToWorld[16],const float rootTranslation[3],
    const SceneLightContext* lightContext,const CarCinematicScreen& view,EcstasyFrame& frame,
    std::uint32_t flags,const std::vector<std::array<float,16>>& matrices)
{
    float transform[16],rootOffset[4];std::memcpy(transform,localToWorld,sizeof(transform));
    float rotation[16];std::memcpy(rotation,localToWorld,sizeof(rotation));
    rotation[12]=rotation[13]=rotation[14]=0.0f;
    eMulVector3(rootOffset,rotation,rootTranslation);
    for(std::size_t axis=0;axis<3;++axis)transform[12+axis]+=rootOffset[axis];
    transform[15]=1.0f;
    return frame.RenderModel(*const_cast<EditorMarkerModel*>(animation.model),transform,
        view,flags,1.0f,0,lightContext,&matrices);
}

void AttachDriverHands(const EditorMarkerAnimationTree& tree,
    std::vector<std::array<float,16>>& matrices,const float targets[2][3],unsigned handMask)
{
    Require(tree.nodeCount==42 && matrices.size()==42 && tree.authoredBytes>=42*96,
        "Driver attachment requires its original 42-bone rig");
    using V=std::array<float,3>;
    const auto subtract=[](V a,V b){for(unsigned i=0;i<3;++i)a[i]-=b[i];return a;};
    const auto dot=[](V a,V b){return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];};
    const auto cross=[](V a,V b){return V{{a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]}};};
    const auto unit=[&](V a){const auto length=std::sqrt(dot(a,a));if(length>1e-7f)for(auto& v:a)v/=length;return a;};
    const auto point=[&](int bone){float bind[16],inverse[16],p[4];std::memcpy(inverse,tree.authoredNodes+bone*96,64);
        vectorMatrixInverseAffine(bind,inverse);const float origin[]{bind[12],bind[13],bind[14],1};
        eMulVector4(p,matrices[bone].data(),origin);return V{{p[0],p[1],p[2]}};};
    const auto rotate=[&](int first,int last,V pivot,V from,V to) {
        from=unit(from);to=unit(to);const float cosine=std::clamp(dot(from,to),-1.0f,1.0f);
        if(cosine>0.999999f)return;
        V axis=cross(from,to);float sine=std::sqrt(dot(axis,axis));
        if(sine<1e-6f){axis=unit(cross(from,std::fabs(from[2])<.9f?V{{0,0,1}}:V{{0,1,0}}));sine=0;}
        else for(auto& v:axis)v/=sine;
        float rotation[16];eIdentity(rotation);
        for(unsigned column=0;column<3;++column)for(unsigned row=0;row<3;++row) {
            V basis{};basis[column]=1;const auto skew=cross(axis,basis);
            rotation[column*4+row]=(column==row?cosine:0)+axis[row]*axis[column]*(1-cosine)+skew[row]*sine;
        }
        float rotated[4];eMulVector3(rotated,rotation,pivot.data());
        for(unsigned a=0;a<3;++a)rotation[12+a]=pivot[a]-rotated[a];
        for(int bone=first;bone<=last;++bone)vectorMatrixMultiply(matrices[bone].data(),rotation,matrices[bone].data());
    };
    // Original Biped: upper arm, forearm, hand, middle finger contact; its
    // contiguous descendants end at the little finger. No leg/body scaling.
    constexpr int arms[2][5]={{17,18,19,24,28},{30,31,32,37,41}};
    for(unsigned side=0;side<2;++side) {
        if(!(handMask&(1u<<side)))continue;
        const auto* arm=arms[side];const V shoulder=point(arm[0]),elbow=point(arm[1]),hand=point(arm[2]),grip=point(arm[3]);
        const V target{{targets[side][0],targets[side][1],targets[side][2]}};
        V wrist=hand;for(unsigned a=0;a<3;++a)wrist[a]+=target[a]-grip[a];
        const auto upper=subtract(elbow,shoulder),lower=subtract(hand,elbow);
        const float l1=std::sqrt(dot(upper,upper)),l2=std::sqrt(dot(lower,lower));
        const float reach=l1+l2-1e-5f;const auto targetVector=subtract(target,shoulder);
        const float targetDistance=std::sqrt(dot(targetVector,targetVector));
        const auto finger=subtract(grip,hand);const float handLength=std::sqrt(dot(finger,finger));
        auto toward=subtract(wrist,shoulder);
        if(dot(toward,toward)>reach*reach && targetDistance<reach+handLength && targetDistance>1e-6f) {
            // Rotate the wrist before asking the elbow to overextend. The
            // intersection preserves the original hand and arm lengths.
            const auto axis=unit(targetVector);V tangent=toward;const auto projected=dot(tangent,axis);
            for(unsigned a=0;a<3;++a)tangent[a]-=axis[a]*projected;tangent=unit(tangent);
            const float along=(reach*reach-handLength*handLength+targetDistance*targetDistance)/(2*targetDistance);
            const float height=std::sqrt(std::max(0.0f,reach*reach-along*along));
            for(unsigned a=0;a<3;++a)wrist[a]=shoulder[a]+axis[a]*along+tangent[a]*height;
            toward=subtract(wrist,shoulder);
        }
        const auto direction=unit(toward);const float distance=std::clamp(std::sqrt(dot(toward,toward)),
            std::fabs(l1-l2)+1e-5f,reach);
        V bend=upper;const float projection=dot(bend,direction);
        for(unsigned a=0;a<3;++a)bend[a]-=direction[a]*projection;
        bend=unit(bend);const float along=(l1*l1-l2*l2+distance*distance)/(2*distance);
        const float height=std::sqrt(std::max(0.0f,l1*l1-along*along));V nextElbow{},nextWrist{};
        for(unsigned a=0;a<3;++a){nextElbow[a]=shoulder[a]+direction[a]*along+bend[a]*height;nextWrist[a]=shoulder[a]+direction[a]*distance;}
        rotate(arm[0],arm[4],shoulder,upper,subtract(nextElbow,shoulder));
        const auto posedElbow=point(arm[1]);
        rotate(arm[1],arm[4],posedElbow,subtract(point(arm[2]),posedElbow),subtract(nextWrist,posedElbow));
        const auto posedHand=point(arm[2]);
        rotate(arm[2],arm[4],posedHand,subtract(point(arm[3]),posedHand),subtract(target,posedHand));
    }
}

std::size_t RenderDriverAnimationPose(DriverPoseCache& cache,CarReplayAnimationController& animation,
    const float localToWorld[16],const float rootTranslation[3],const float rotations[][4],
    std::size_t rotationCount,const SceneLightContext* lightContext,
    const CarCinematicScreen& view,EcstasyFrame& frame,std::uint32_t flags,const float handTargets[2][3],unsigned handMask)
{
    if(!animation.model || !animation.model->solid)return 0;
    const auto* tree=editorMarkerModelAnimationTree(animation.model);
    if(!tree || tree->nodeCount<=0)return 0;
    Require(localToWorld && rootTranslation,"Animation pose lacks its authored skeleton or quaternion table");
    const auto& matrices=cache.Prepare(*tree,rotations,rotationCount);
    if(handTargets) {
        auto attached=matrices;AttachDriverHands(*tree,attached,handTargets,handMask);
        return renderPosedAnimation(animation,localToWorld,rootTranslation,lightContext,view,frame,flags,attached);
    }
    return renderPosedAnimation(animation,localToWorld,rootTranslation,lightContext,view,frame,flags,matrices);
}
std::size_t RenderAnimationPose(CarReplayAnimationController& animation,
    const float localToWorld[16],const float rootTranslation[3],
    const float rotations[][4],std::size_t rotationCount,const SceneLightContext* lightContext,
    const CarCinematicScreen& view,EcstasyFrame& frame,std::uint32_t flags,
    std::vector<std::array<float,16>>* posedMatrices)
{
    // PAL1A6B80 uses this model's resource-owned tree, then sends all the
    // posed matrices to the same eModel::RenderStrips owner. The native
    // frame retains the resulting vertices until physical GPU completion.
    if(!animation.model || !animation.model->solid)return 0;
    const auto* tree=editorMarkerModelAnimationTree(animation.model);
    if(!tree || tree->nodeCount<=0)return 0;
    const auto count=static_cast<std::size_t>(tree->nodeCount);
    Require(localToWorld && rootTranslation && rotations && count<=rotationCount &&
        tree->authoredNodes && count<=tree->authoredBytes/96,
        "Animation pose lacks its authored skeleton or quaternion table");
    // Use the caller-owned native pose directly when the NIS also needs it
    // for hand props. The previous path allocated an internal bone array and
    // then copied every matrix to an additional caller allocation per actor.
    std::vector<std::array<float,16>> localMatrices;
    auto& matrices=posedMatrices ? *posedMatrices : localMatrices;
    matrices.resize(count);
    // Authored bone links are signed 8-bit indices. Common animation trees
    // fit in stack storage. Retain the original dynamic path for larger
    // unusual trees so that their validation and failure semantics remain.
    std::array<std::uint8_t,128> inlineVisited{};
    std::vector<std::uint8_t> largeVisited;
    if(count>inlineVisited.size())largeVisited.resize(count);
    std::uint8_t* visited=count>inlineVisited.size() ? largeVisited.data() : inlineVisited.data();
    // PoseMatrixRecursive1A6E00: local quaternion/translation, parent,
    // then each first-child/next-sibling link. Node0 is the authored root.
    const auto pose=[&](const auto& self,std::size_t index,const float parent[16])->void {
        Require(index<count && !visited[index],"Animation hierarchy has an invalid or repeated bone");
        visited[index]=true;
        const auto* node=tree->authoredNodes+index*96;
        auto& matrix=matrices[index];
        vectorQuaternionToMatrix(rotations[index],matrix.data());
        for(std::size_t axis=0;axis<3;++axis)
            std::memcpy(&matrix[12+axis],node+0x40+axis*4,sizeof(float));
        eMulMatrix(matrix.data(),matrix.data(),parent);
        if(nBoneScale>=0 && index==static_cast<std::size_t>(nBoneScale))
            for(std::size_t column=0;column<3;++column)
                for(std::size_t row=0;row<4;++row)
                    matrix[column*4+row]*=vBoneScale[column];
        std::int8_t child;std::memcpy(&child,node+0x4e,1);
        while(child) {
            Require(child>0 && static_cast<std::size_t>(child)<count,
                "Animation child index exceeds its authored tree");
            self(self,static_cast<std::size_t>(child),matrix.data());
            std::memcpy(&child,tree->authoredNodes+static_cast<std::size_t>(child)*96+0x4f,1);
        }
    };
    float identity[16];eIdentity(identity);pose(pose,0,identity);
    for(std::size_t index=0;index<count;++index) {
        Require(visited[index],"Animation tree contains a bone outside its root hierarchy");
        float inverseBind[16];std::memcpy(inverseBind,tree->authoredNodes+index*96,sizeof(inverseBind));
        eMulMatrix(matrices[index].data(),inverseBind,matrices[index].data());
    }
    // The caller's NIS hand-prop palette and the driver-owned local cache
    // both reach the same synchronous model consumer. Only frame-owned
    // skinned strips survive this call; no palette pointer reaches the GPU.
    return renderPosedAnimation(animation,localToWorld,rootTranslation,lightContext,view,frame,flags,matrices);
}
}


// Original eAnimation::SetAnimation, PAL1A6968..1A69BC.

void carReplayAnimationSelect(CarReplayAnimationController* controller,uint32_t key,float phase)
{
    if (controller->primaryKey!=key) {
        controller->primaryKey=key;controller->primary=carReplayAnimationFind(controller->catalogue,key);
    }
    controller->phase=phase;controller->blend=1.0f;
}


