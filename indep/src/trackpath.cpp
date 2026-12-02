#include "indep/inc/QuickSpline.hpp"
#include "bware/inc/bMath.hpp"
#include "indep/inc/TrackPath.hpp"
#include "indep/inc/TrackRoute.hpp"
#include "indep/inc/Track.hpp"
#include "indep/inc/DrivingChoice.hpp"
#include "bware/inc/bMath.hpp"
#include "indep/inc/Replay.hpp"
#include "bware/inc/bWare.hpp"

#include "bware/inc/bChunk.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <new>
#include <array>

#include <math.h>
#include <stdlib.h>
#include <string.h>

namespace {
bool sourceFrameValid(const TrackRoute* route,const TrackSourcePathFrame& frame)
{
    return route && route->sourceRoadNodes && frame.section>=0 && frame.section<route->sectionCount &&
        (frame.direction==1 || frame.direction==-1) && frame.node>=0 &&
        frame.node<route->sections[frame.section].nodeCount;
}
void sourceClearFrame(TrackSourcePathFrame& frame) { frame={-1,-1,0}; }
void sourceNodePosition(const TrackRoute* route,int32_t section,int32_t node,float point[3])
{
    const int32_t index=route->sections[section].firstNode+node;
    point[0]=route->nodes[index].point[0];point[1]=route->nodes[index].point[1];
    point[2]=route->sourceRoadNodes[index].elevation;
}
float sourceSquaredDistance(const float a[3],const float b[3])
{
    const double x=static_cast<double>(a[0])-b[0],y=static_cast<double>(a[1])-b[1],
        z=static_cast<double>(a[2])-b[2];
    return static_cast<float>(x*x+y*y+z*z);
}
void sourceClosestSample(const TrackRoute* route,int32_t section,const float point[3],
    int32_t& sample,float& distance)
{
    const auto& range=route->sections[section];float best=std::numeric_limits<float>::max();sample=-1;
    for(int32_t i=0;i<range.nodeCount;++i) {
        float p[3];sourceNodePosition(route,section,i,p);const float candidate=sourceSquaredDistance(p,point);
        if(candidate<best){best=candidate;sample=i;}
    }
    for(int32_t i=1;i<range.nodeCount;++i) {
        float a[3],b[3];sourceNodePosition(route,section,i-1,a);sourceNodePosition(route,section,i,b);
        double dot=0;for(int k=0;k<3;++k)dot+=(static_cast<double>(point[k])-a[k])*(b[k]-a[k]);
        const double length=static_cast<double>(route->sourceNodeArc[range.firstNode+i])-
            route->sourceNodeArc[range.firstNode+i-1];
        const double denominator=length*length;
        if(dot>0 && dot<denominator) {
            const float fraction=static_cast<float>(dot/denominator);float projected[3];
            for(int k=0;k<3;++k)projected[k]=a[k]+(b[k]-a[k])*fraction;
            const float candidate=sourceSquaredDistance(projected,point);
            if(candidate<best){best=candidate;sample=fraction<.5f?i-1:i;}
        }
    }
    distance=std::sqrt(best);
}
void sourceUpdateBranch(TrackSourcePathState* path)
{
    if(!sourceFrameValid(path->route,path->current))return;
    const auto* route=path->route;
    const int32_t endpoint=route->sourceSectionEndpoints[path->current.section*2+
        (path->current.direction>0?1:0)];
    const auto& vertex=route->sourceEndpoints[endpoint];int32_t candidates[8],count=0;
    for(int32_t i=0;i<vertex.count;++i)if(vertex.sections[i]!=path->current.section)
        candidates[count++]=vertex.sections[i];
    for(int32_t i=0;i<count;++i)if(path->next.section==candidates[i])return;
    const int32_t selected=path->choose?path->choose(path->chooseContext,path,candidates,count,endpoint):
        (count?candidates[0]:-1);
    // The release explicitly uses the current section when the chooser returns null.
    path->next.section=selected>=0 && selected<route->sectionCount?selected:path->current.section;
    const auto& range=route->sections[path->next.section];
    const auto* ends=route->sourceSectionEndpoints+path->next.section*2;
    path->next.direction=endpoint!=ends[0] && endpoint==ends[1]?-1:1;
    path->next.node=path->next.direction<0?range.nodeCount-1:0;
}
bool sourceInsideQuad(const float point[3],const float* a,const float* b,const float* c,const float* d)
{
    const float* vertices[4]={a,b,c,d};bool positive=false,negative=false;
    for(int i=0;i<4;++i) {
        const auto* first=vertices[i];const auto* second=vertices[(i+1)%4];
        const double cross=(static_cast<double>(second[0])-first[0])*(point[1]-first[1])-
            (static_cast<double>(second[1])-first[1])*(point[0]-first[0]);
        positive|=cross>0;negative|=cross<0;
    }
    return !(positive&&negative) && (positive||negative);
}
}

void trackSourcePathInitialize(TrackSourcePathState* path,const TrackRoute* route,
    TrackSourcePathChoose choose,void* context)
{
    memset(path,0,sizeof(*path));path->route=route;path->choose=choose;path->chooseContext=context;
    sourceClearFrame(path->previous);sourceClearFrame(path->current);sourceClearFrame(path->next);
}
int32_t trackSourcePathBind(TrackSourcePathState* path,int32_t section,int32_t node,int32_t direction)
{
    const TrackSourcePathFrame selected={section,node,direction};
    if(!path || !sourceFrameValid(path->route,selected) || !path->route->sourceSectionEndpoints)return 0;
    if(section==path->next.section)path->previous=path->current;
    else sourceClearFrame(path->previous);
    path->current=selected;sourceUpdateBranch(path);return 1;
}
int32_t trackSourcePathLocate(const TrackSourcePathState* path,int32_t offset,TrackSourcePathFrame* output)
{
    if(!path || !output || !sourceFrameValid(path->route,path->current))return 0;
    *output=path->current;int32_t sample=output->node+(output->direction>0?offset:-offset);
    const int32_t count=path->route->sections[output->section].nodeCount;
    if(sample<0 || sample>=count) {
        const bool before=sample<0;
        const auto& neighbor=before?(output->direction>0?path->previous:path->next):
            (output->direction>0?path->next:path->previous);
        const int32_t endpoint=path->route->sourceSectionEndpoints[output->section*2+(before?0:1)];
        const int32_t displacement=before?-sample:sample-count+1;
        if(sourceFrameValid(path->route,neighbor)) {
            *output=neighbor;const int32_t neighborCount=path->route->sections[neighbor.section].nodeCount;
            sample=path->route->sourceSectionEndpoints[neighbor.section*2]==endpoint?
                displacement:neighborCount-displacement-1;
        }
    }
    output->node=std::clamp(sample,0,static_cast<int32_t>(path->route->sections[output->section].nodeCount)-1);
    return 1;
}
int32_t trackSourcePathSample(const void* context,int32_t offset,DriverSourceRoadSample* sample)
{
    const auto* path=static_cast<const TrackSourcePathState*>(context);TrackSourcePathFrame frame;
    if(!sample || !trackSourcePathLocate(path,offset,&frame))return 0;
    const auto* route=path->route;const auto& range=route->sections[frame.section];
    const int32_t first=frame.node==range.nodeCount-1?frame.node-1:frame.node;
    float a[3],b[3];sourceNodePosition(route,frame.section,first,a);sourceNodePosition(route,frame.section,first+1,b);
    sourceNodePosition(route,frame.section,frame.node,sample->rawCenter);
    float length=0;for(int k=0;k<3;++k){sample->tangent[k]=b[k]-a[k];length+=sample->tangent[k]*sample->tangent[k];}
    length=std::sqrt(length);if(!(length>0))return 0;
    for(float& value:sample->tangent)value/=length;
    const float horizontal=std::hypot(sample->tangent[0],sample->tangent[1]);if(!(horizontal>0))return 0;
    const float across[3]={sample->tangent[1]/horizontal,-sample->tangent[0]/horizontal,0};
    const auto& source=route->sourceRoadNodes[range.firstNode+frame.node];
    // Frame reflection exchanges semantic left/right; source vector12/15
    // identities must nevertheless remain those of sample_section_pose.
    const float width12=route->sourceReflectLegacyY?source.rightWidth:source.leftWidth;
    const float width15=route->sourceReflectLegacyY?source.leftWidth:source.rightWidth;
    for(int k=0;k<3;++k) {
        sample->preferredCenter[k]=sample->rawCenter[k]+across[k]*source.preferredAcross;
        sample->boundary12[k]=sample->rawCenter[k]+across[k]*width12;
        sample->boundary15[k]=sample->rawCenter[k]+across[k]*width15;
    }
    return 1;
}
int32_t trackSourcePathView(const TrackSourcePathState* path,DriverSourcePathView* view)
{
    if(!view || !path || !sourceFrameValid(path->route,path->current))return 0;
    const int32_t count=path->route->sections[path->current.section].nodeCount;
    const int32_t previous=sourceFrameValid(path->route,path->previous)?path->route->sections[path->previous.section].nodeCount:0;
    const int32_t next=sourceFrameValid(path->route,path->next)?path->route->sections[path->next.section].nodeCount:0;
    *view={};view->context=path;view->sample=trackSourcePathSample;view->direction=path->current.direction;
    view->neighboringSection=[](const void* context,const CarMovement* other)->int32_t {
        if(!other || !other->bindings.owner)return 0;
        const auto* own=static_cast<const TrackSourcePathState*>(context);
        const auto* group=carDriverCurrentGroup(other->bindings.owner->Driver(),0);
        if(!group || group->category!=0)return 0;
        return group->id==own->previous.section || group->id==own->current.section || group->id==own->next.section;
    };
    view->length=(path->current.direction>0?count-path->current.node:path->current.node)+next;
    view->minimumOffset=-std::min(100,(path->current.direction>0?path->current.node:count-path->current.node)+previous);
    view->measurementLength=std::min(view->length,20);
    view->lateralHandedness=path->route->sourceReflectLegacyY?1.0f:-1.0f;return 1;
}
int32_t trackSourcePathTrafficChoose(void*,const TrackSourcePathState* path,const int32_t* sections,
    int32_t count,int32_t endpoint)
{
    int32_t least=-1,single=-1;uint32_t leastCost=0;
    for(int32_t i=0;i<count;++i) {
        const int32_t candidate=sections[i],side=path->current.direction>0?0:1;
        if(path->route->sourceSectionEndpoints[candidate*2+side]!=endpoint)continue;
        const auto cost=path->route->sourceSectionUseCounts[candidate];
        if(least<0 || cost<leastCost){least=candidate;leastCost=cost;}
        if(cost==1u)single=candidate;
    }
    return single>=0?single:least>=0?least:count?sections[0]:-1;
}
int32_t trackSourcePathLeastChoose(void*,const TrackSourcePathState* path,const int32_t* sections,
    int32_t count,int32_t endpoint)
{
    int32_t least=-1;uint32_t cost=0;
    for(int32_t i=0;i<count;++i) {
        const int32_t candidate=sections[i];
        if(path->route->sourceSectionEndpoints[candidate*2]!=endpoint)continue;
        const auto candidateCost=path->route->sourceSectionUseCounts[candidate];
        if(least<0 || candidateCost<cost){least=candidate;cost=candidateCost;}
    }
    return least>=0?least:count?sections[0]:-1;
}
int32_t trackSourcePathRefresh(TrackSourcePathState* path,const float position[3],
    const float heading[3],int32_t forcedDirection)
{
    if(!path || !path->route || !path->route->sourceEndpointCount || !position || !heading)return 0;
    int32_t selected=-1,node=-1;float closest=std::numeric_limits<float>::max();
    DriverSourceRoadSample previous,current,next;TrackSourcePathFrame nextFrame;
    if(trackSourcePathSample(path,-1,&previous) && trackSourcePathSample(path,0,&current) &&
       trackSourcePathSample(path,1,&next)) {
        if(sourceInsideQuad(position,current.boundary12,current.boundary15,next.boundary15,next.boundary12) &&
            trackSourcePathLocate(path,1,&nextFrame))selected=nextFrame.section;
        else if(sourceInsideQuad(position,previous.boundary12,previous.boundary15,current.boundary15,current.boundary12))
            selected=path->current.section;
    }
    if(selected>=0)sourceClosestSample(path->route,selected,position,node,closest);
    else for(int32_t section=0;section<path->route->sectionCount;++section) {
        int32_t candidate;float distance;sourceClosestSample(path->route,section,position,candidate,distance);
        if(section==path->previous.section || section==path->current.section || section==path->next.section) {
            const auto& value=path->route->sourceRoadNodes[path->route->sections[section].firstNode+candidate];
            distance-=std::max(std::fabs(value.leftWidth),std::fabs(value.rightWidth));
        }
        if(selected<0 || distance<closest){selected=section;node=candidate;closest=distance;}
    }
    if(selected<0)return 0;
    TrackSourcePathState probe=*path;probe.current={selected,node,1};DriverSourceRoadSample sample;
    if(!trackSourcePathSample(&probe,0,&sample))return 0;
    // The PC path belongs to connected half-edges, whose stored source
    // orientation can reverse at a junction. Do not carry the first spawn's
    // +/- sign onto a differently oriented successor, or infer a U-turn
    // simply because a traffic body is executing recovery steering.
    int32_t connectedDirection=0;
    if(path->route->nativePreparedInputVersion>=33u && path->choose==trackSourcePathTrafficChoose) {
        for(const auto& frame:{path->current,path->next,path->previous})
            if(frame.section==selected && sourceFrameValid(path->route,frame)){connectedDirection=frame.direction;break;}
    }
    const int32_t direction=connectedDirection?connectedDirection:forcedDirection?forcedDirection:
        (heading[0]*sample.tangent[0]+heading[1]*sample.tangent[1]>=0?1:-1);
    if(path->current.section!=selected || path->current.direction!=direction)
        return trackSourcePathBind(path,selected,node,direction);
    path->current.node=node;sourceUpdateBranch(path);return 1;
}
int32_t trackSourcePathTarget(TrackSourcePathState* path,const float position[3],float distance,
    DriverSourceRoadSample* sample)
{
    DriverSourceRoadSample current;if(distance<0 || !trackSourcePathSample(path,0,&current))return 0;
    float projection=0;for(int k=0;k<3;++k)projection+=(current.rawCenter[k]-position[k])*current.tangent[k];
    distance-=projection*static_cast<float>(path->current.direction);
    DriverSourcePathView view;if(!trackSourcePathView(path,&view))return 0;
    float traveled=0;int32_t offset=0;DriverSourceRoadSample previous=current;
    if(distance>=0)for(offset=1;offset<view.length;++offset) {
        if(!trackSourcePathSample(path,offset,&current))return 0;
        const float segment=std::hypot(current.rawCenter[0]-previous.rawCenter[0],current.rawCenter[1]-previous.rawCenter[1]);
        traveled+=segment;
        if(distance<traveled)break;
        previous=current;
    }
    if(!trackSourcePathSample(path,offset,sample))return 0;
    if(distance<traveled && trackSourcePathSample(path,offset-1,&previous)) {
        const float length=std::sqrt(sourceSquaredDistance(sample->rawCenter,previous.rawCenter));
        const float remainder=traveled-distance;
        if(remainder<length && length>0) {
            const float weight=remainder/length;
            float* vectors[]={sample->rawCenter,sample->preferredCenter,sample->boundary12,sample->boundary15,sample->tangent};
            const float* before[]={previous.rawCenter,previous.preferredCenter,previous.boundary12,previous.boundary15,previous.tangent};
            for(int v=0;v<5;++v)for(int k=0;k<3;++k)vectors[v][k]=vectors[v][k]*(1-weight)+before[v][k]*weight;
            const float normal=std::sqrt(sample->tangent[0]*sample->tangent[0]+sample->tangent[1]*sample->tangent[1]+sample->tangent[2]*sample->tangent[2]);
            if(normal>0)for(float& value:sample->tangent)value/=normal;
        }
    }
    return 1;
}
int32_t trackSourcePathUpdateSample(TrackSourcePathState* path,const float position[3])
{
    if(!path || !position || !sourceFrameValid(path->route,path->current))return 0;
    float closest=std::numeric_limits<float>::max();int32_t selected=-1;
    for(int32_t node=0;node<path->route->sections[path->current.section].nodeCount;++node) {
        float point[3];sourceNodePosition(path->route,path->current.section,node,point);
        const float distance=sourceSquaredDistance(point,position);
        if(distance<closest){closest=distance;selected=node;}
    }
    path->current.node=selected;return selected>=0;
}
void trackSourcePathReverse(TrackSourcePathState* path)
{
    std::swap(path->previous,path->next);
    path->previous.direction=-path->previous.direction;path->current.direction=-path->current.direction;
    path->next.direction=-path->next.direction;
}
float trackSourcePathHeading(const TrackRoute* route,const float nativeForward[3])
{
    const float physicalX=route && route->sourceReflectLegacyY?nativeForward[1]:-nativeForward[1];
    return std::atan2(physicalX,-nativeForward[0])*.15915494309189535f;
}
void trackSourcePathSnapshot(TrackSourcePathState* path,ReplaySnapshot* snapshot)
{
    TrackSourcePathFrame frames[3]={path->previous,path->current,path->next};
    replaySnapshotMoveData(snapshot,frames,static_cast<int32_t>(sizeof(frames)),-1,0);
    if(!snapshot->restoring)return;
    for(const auto& frame:frames)if(frame.direction && !sourceFrameValid(path->route,frame)) {
        snapshot->result=REPLAY_SNAPSHOT_UNRESOLVED_REFERENCE;return;
    }
    path->previous=frames[0];path->current=frames[1];path->next=frames[2];
}

int32_t trackRouteTrafficGroupFirst(const TrackRoute* route,int32_t forward)
{
    if(route && route->nativePreparedPaths && route->nativeTrafficCount)return route->nativeTrafficFirst[forward?1:0];
    if(route && (route->sourceRoadFlags&16u))
        return route->sourceTrafficFirst+(forward?0:route->sourceTrafficCount);
    return forward ? 50 : ((route && (route->sourceRoadFlags&8u)) ? 70 : 60);
}

int32_t trackRouteTrafficGroupCount(const TrackRoute* route)
{
    if(route && route->nativePreparedPaths && route->nativeTrafficCount)return route->nativeTrafficCount;
    if(route && (route->sourceRoadFlags&16u))return route->sourceTrafficCount;
    return route && (route->sourceRoadFlags&8u) ? 20 : 10;
}

int32_t trackRouteTrafficGroupForward(const TrackRoute* route,int32_t groupId)
{
    const int32_t first=trackRouteTrafficGroupFirst(route,1);
    return first<=groupId && groupId<first+trackRouteTrafficGroupCount(route);
}

int32_t trackSourceDriveNearestPoint(const TrackRoute* route,const float point[2])
{
    if(!route || !route->sourceDrivePoints || route->sourceDrivePointCount<=0 || !point)return -1;
    const auto distance=[&](int32_t index) {
        const auto& sample=route->sourceDrivePoints[index];
        const double x=static_cast<double>(point[0])-sample.position[0];
        const double y=static_cast<double>(point[1])-sample.position[1];
        return x*x+y*y;
    };
    int32_t selected=0;
    float closest=static_cast<float>(distance(0));
    for(int32_t index=1;index<route->sourceDrivePointCount;++index) {
        const double candidate=distance(index);
        if(candidate<static_cast<double>(closest)) {
            closest=static_cast<float>(candidate);selected=index;
        }
    }
    return selected;
}

int32_t trackSourceDrivePointAhead(const TrackRoute* route,const float origin[2],
    const float target[2],int32_t forward)
{
    const int32_t from=trackSourceDriveNearestPoint(route,origin);
    const int32_t to=trackSourceDriveNearestPoint(route,target);
    if(from<0 || to<0)return -1;
    // PC roadblock_location_manager_reserve_location admits a point behind
    // the car only on a circuit. Reverse layouts are independently authored.
    return route->sourceDriveCircuit || (forward ? from<=to : to<=from);
}

namespace {
// Live track changes and Replay can invalidate cached node borrows. Native
// pointer subtraction/comparison across different allocations is undefined;
// validate an index before dereferencing a node, preserving all valid PAL
// node selection and spline math unchanged.
static int32_t trackRouteOwnedNodeIndex(const TrackRoute* route,const TrackRouteNode* node)
{
    if (!route || !node || !route->nodes || route->nodeCount<=0) return -1;
    const auto first=reinterpret_cast<std::uintptr_t>(route->nodes);
    const auto current=reinterpret_cast<std::uintptr_t>(node);
    if (current<first) return -1;
    const auto offset=current-first;
    if (offset % sizeof(TrackRouteNode) != 0 ||
        offset/sizeof(TrackRouteNode)>=static_cast<std::uintptr_t>(route->nodeCount)) return -1;
    return static_cast<int32_t>(offset/sizeof(TrackRouteNode));
}

static inline float trackRouteDistance2(const float first[2], const float second[2])
{
    const float x = first[0] - second[0];
    const float y = first[1] - second[1];
    const float squaredX = x * x, squaredY = y * y;
    return sqrtf(squaredX + squaredY);
}

// Explicit PCR1 continuous-road adapter. The PC path graph is piecewise
// linear and its lap coordinate counts down; the importer publishes the
// equivalent increasing coordinate in node.distance. Original PS2 routes
// retain their existing spline and distance algorithms below.
static bool sourcePolyline(const TrackRoute* route)
{
    return route && (route->sourceRoadFlags&1u) && route->sourceRoadNodes;
}
static float sourceRouteWrap(float value,float period)
{
    value=std::fmod(value,period);
    return value<0.0f ? value+period:value;
}
static bool sourceRouteAtPoint(const TrackRoute* route,TrackRouteLocation* output,
    const float point[2],const float* elevation=nullptr,int32_t ownedSection=-1)
{
    if(!output || !point || !route->sections || !route->nodes || !(route->length>0.0f) ||
       !std::isfinite(point[0]) || !std::isfinite(point[1]))return false;
    float closest=std::numeric_limits<float>::max(),fraction=0.0f;
    std::int32_t selected=-1;
    const auto inspect=[&](std::int32_t section) {
        const auto& range=route->sections[section];
        for(std::int32_t i=range.firstNode;i+1<range.endNode;++i) {
            const auto& first=route->nodes[i];const auto& next=route->nodes[i+1];
            const float dx=next.point[0]-first.point[0],dy=next.point[1]-first.point[1];
            const float baseZ=route->sourceRoadNodes[i].elevation;
            const float dz=elevation ? route->sourceRoadNodes[i+1].elevation-baseZ:0.0f;
            const float z=elevation ? *elevation-baseZ:0.0f;
            const float squared=dx*dx+dy*dy+dz*dz;if(!(squared>0.0f))continue;
            const float t=std::clamp(((point[0]-first.point[0])*dx+(point[1]-first.point[1])*dy+z*dz)/squared,0.0f,1.0f);
            const float ex=point[0]-(first.point[0]+dx*t),ey=point[1]-(first.point[1]+dy*t);
            const float ez=z-t*dz;
            const float distance=ex*ex+ey*ey+ez*ez;
            if(distance<closest){closest=distance;selected=i;fraction=t;}
        }
    };
    // Preserve the currently borrowed branch at an exactly shared junction.
    // No guessed radius/angle or unrelated route is used to choose a branch.
    const auto previous=trackRouteOwnedNodeIndex(route,output->node);
    const auto previousSection=previous>=0 ? route->nodes[previous].section:-1;
    if(ownedSection>=0)inspect(ownedSection);
    else {
        if(previousSection>=0 && previousSection<route->sectionCount)inspect(previousSection);
        for(std::int32_t section=0;section<route->sectionCount;++section)
            if(section!=previousSection)inspect(section);
    }
    if(selected<0)return false;
    const auto& first=route->nodes[selected];const auto& next=route->nodes[selected+1];
    const float dx=next.point[0]-first.point[0],dy=next.point[1]-first.point[1],length=std::sqrt(dx*dx+dy*dy);
    const bool unranked=(route->sourceRoadFlags&16u) && (route->sections[first.section].flags&1u);
    float distance=first.distance+(next.distance-first.distance)*fraction;
    // An open PC route has a linear countdown domain. Modulo here joins
    // its terminal road back to its beginning and can manufacture a lap.
    const bool linear=route->nativePreparedPaths && !route->sourceDriveCircuit;
    distance=unranked?-1.0f:(linear?distance:sourceRouteWrap(distance,route->length));
    output->node=&first;output->parameter=static_cast<float>(selected-route->sections[first.section].firstNode)+fraction;
    output->point[0]=point[0];output->point[1]=point[1];
    const float sign=route->reverse ? -1.0f:1.0f;
    output->direction[0]=sign*dx/length;output->direction[1]=sign*dy/length;
    if(route->reverse && !unranked)distance=linear?route->length-distance:sourceRouteWrap(route->length-distance,route->length);
    output->distance=distance;output->progress=unranked?-1.0f:distance/route->length;
    return true;
}
static bool sourcePreparedLinearDistance(const TrackRoute* route)
{
    return sourcePolyline(route) && route->nativePreparedPaths && route->nativePreparedInputVersion>=26u &&
        route->sourceDrivePoints && route->sourceDrivePointCount>1 && !route->sourceDriveCircuit;
}
static bool sourceRouteAtDistance(const TrackRoute* route,TrackRouteLocation* output,float distance,float across)
{
    if(!output || !std::isfinite(distance) || !std::isfinite(across) || !(route->length>0.0f))return false;
    const bool linear=sourcePreparedLinearDistance(route);
    const float requested=linear?std::clamp(distance,0.0f,route->length):distance;
    const float oriented=route->reverse?route->length-requested:requested;
    const float target=linear?oriented:sourceRouteWrap(oriented,route->length);
    std::int32_t selected=-1;float fraction=0.0f;
    std::uint32_t priority=std::numeric_limits<std::uint32_t>::max();
    for(std::int32_t section=0;section<route->sectionCount;++section) {
        const auto& range=route->sections[section];
        if((route->sourceRoadFlags&16u) && (range.flags&1u))continue;
        const auto useCount=route->sourceSectionUseCounts[section];
        if(useCount>priority)continue;
        for(std::int32_t i=range.firstNode;i+1<range.endNode;++i) {
            const auto& first=route->nodes[i];const auto& next=route->nodes[i+1];
            const float span=next.distance-first.distance;if(span==0.0f)continue;
            const float lower=std::min(first.distance,next.distance),upper=std::max(first.distance,next.distance);
            const float equivalent=linear?target:target+std::ceil((lower-target)/route->length)*route->length;
            if(equivalent<lower || equivalent>upper)continue;
            if(selected>=0 && useCount==priority)continue;
            const float dx=next.point[0]-first.point[0],dy=next.point[1]-first.point[1];
            if(!(dx*dx+dy*dy>0.0f))continue;
            selected=i;fraction=(equivalent-first.distance)/span;priority=useCount;
        }
    }
    if(selected<0)return false;
    const auto& first=route->nodes[selected];const auto& next=route->nodes[selected+1];
    const float dx=next.point[0]-first.point[0],dy=next.point[1]-first.point[1],length=std::sqrt(dx*dx+dy*dy),sign=route->reverse ? -1.0f:1.0f;
    const float direction[2]={sign*dx/length,sign*dy/length};
    output->node=&first;output->parameter=static_cast<float>(selected-route->sections[first.section].firstNode)+fraction;
    output->point[0]=first.point[0]+dx*fraction+direction[1]*across;
    output->point[1]=first.point[1]+dy*fraction-direction[0]*across;
    output->direction[0]=direction[0];output->direction[1]=direction[1];
    output->distance=linear?requested:sourceRouteWrap(distance,route->length);output->progress=output->distance/route->length;
    return true;
}


// PAL207BD0..207C68, native index adaptation of the same retained node owner.
void trackPathSnapshotNode(const TrackRoute* route,const TrackRouteNode** node,ReplaySnapshot* snapshot)
{
    int16_t index=-1;
    if(*node) {
        int32_t found=-1;
        for(int32_t i=0;i<route->nodeCount;++i)if(&route->nodes[i]==*node){found=i;break;}
        hp2::Require(found>=0 && found<=32767,"Replay track-path node is not a representable authored index");
        index=static_cast<int16_t>(found);
    }
    replaySnapshotMoveData(snapshot,&index,2,2,1);
    hp2::Require(index<0 || index<route->nodeCount,"Replay track-path node is out of bounds");
    *node=index<0?nullptr:&route->nodes[index];
}
}

// PAL208768..2087F8. The route coordinate keeps its actual authored node;
// the stream never embeds a wider host pointer or another topology owner.
void trackRouteLocationSnapshot(const TrackRoute* route,TrackRouteLocation* location,ReplaySnapshot* snapshot)
{
    replaySnapshotBeginSection(snapshot,nullptr,"TrackPathCoordinate");
    replaySnapshotMoveData(snapshot,location->point,8,-1,0);
    trackPathSnapshotNode(route,&location->node,snapshot);
    replaySnapshotMoveFloat(snapshot,&location->parameter);
    replaySnapshotMoveFloat(snapshot,&location->progress);
    replaySnapshotMoveFloat(snapshot,&location->distance);
    replaySnapshotMoveData(snapshot,location->direction,8,-1,0);
    replaySnapshotEndSection(snapshot);
}

float trackWrappedDelta(float period, float position, float reference)
{
    const float delta = position - reference;
    const float halfPeriod = period * 0.5f;
    if (delta < -halfPeriod)
        return delta + period;
    if (halfPeriod < delta)
        return delta - period;
    return delta;
}

float trackWrappedDelta100(float position, float reference)
{
    const float delta = position - reference;
    if (delta < -50.0f)
        return delta + 100.0f;
    if (50.0f < delta)
        return delta - 100.0f;
    return delta;
}

float trackWrappedDeltaUnit(float position, float reference)
{
    const float delta = position - reference;
    if (delta < -0.5f)
        return delta + 1.0f;
    if (0.5f < delta)
        return delta - 1.0f;
    return delta;
}

const TrackRouteNode* trackRouteFindNearestNode(const TrackRoute* route, const float point[2])
{
    const TrackRouteNode* selected = NULL;
    float minimum = 0.0f;
    for (int section = 0; section < route->sectionCount; ++section) {
        const TrackRouteSection* range = &route->sections[section];
        for (int node = range->firstNode; node < range->endNode; ++node) {
            const TrackRouteNode* candidate = &route->nodes[node];
            const float distance = trackRouteDistance2(candidate->point, point);
            if (!selected || distance < minimum) { minimum = distance; selected = candidate; }
        }
    }
    return selected;
}

const TrackRouteNode* trackRouteFindLocalNode(const TrackRoute* route, const float point[2], const TrackRouteNode* node)
{
    const int32_t index=trackRouteOwnedNodeIndex(route,node);
    if (index<0 || !point || !route->sections || node->section<0 ||
        node->section>=route->sectionCount) return NULL;
    const TrackRouteSection* section = &route->sections[node->section];
    if (section->firstNode<0 || section->endNode>route->nodeCount ||
        index<section->firstNode || index>=section->endNode) return NULL;
    const TrackRouteNode* candidates[3] = {node, NULL, NULL};
    int count = 1;
    if (index != section->firstNode) candidates[count++] = node - 1;
    else if (section->closed) candidates[count++] = &route->nodes[section->endNode - 1];
    if (index != section->endNode - 1) candidates[count++] = node + 1;
    else if (section->closed) candidates[count++] = &route->nodes[section->firstNode];
    const TrackRouteNode* selected = NULL;
    float minimum = 0.0f;
    for (int candidate = 0; candidate < count; ++candidate) {
        const float distance = trackRouteDistance2(point, candidates[candidate]->point);
        if (!selected || distance < minimum) { minimum = distance; selected = candidates[candidate]; }
    }
    return selected;
}

TrackRouteLocation* trackRouteLocationInitialize(TrackRouteLocation* location)
{
    memset(location, 0, sizeof(*location));
    location->direction[0] = 1.0f;
    return location;
}

// PAL208350, the original distance/across overload. Keep the final branch
// at20851C exactly: it repeats only when the decremented node count is zero.
// The other moved-node path reaches208528 with an unwritten stack direction.
// Native C++ rejects that undefined source domain instead of inventing a
// tangent or making an uninitialized-memory value part of the game state.
int32_t trackRoutePositionAtDistance(const TrackRoute* route,TrackRouteLocation* location,
    float distance,float across,int32_t sectionIndex)
{
    if(sourcePolyline(route))return sourceRouteAtDistance(route,location,distance,across)?1:0;
    if (!route || !location || !route->sections || route->sectionCount<=0 ||
        route->nodeCount<=0 || !route->nodes || !(route->length>0.0f) ||
        !std::isfinite(route->length) || !std::isfinite(distance) || !std::isfinite(across)) return 0;
    const TrackRouteNode* node=location->node;
    if(node && (!std::isfinite(location->parameter) || !std::isfinite(location->point[0]) ||
        !std::isfinite(location->point[1]))) return 0;
    if (!node) {
        if (sectionIndex<0 || sectionIndex>=route->sectionCount) return 0;
        const int32_t index=route->sections[sectionIndex].firstNode;
        if (index>=0) {
            if (index>=route->nodeCount) return 0;
            node=route->nodes+index;
        }
        if (!node) return 0;
    }
    int32_t remaining=route->nodeCount;
    float direction[2];
    for (;;) {
        const auto index=trackRouteOwnedNodeIndex(route,node);
        if (index<0 || node->section<0 || node->section>=route->sectionCount) return 0;
        const auto& section=route->sections[node->section];
        if (section.firstNode<0 || section.endNode>route->nodeCount ||
            section.firstNode>=section.endNode || index<section.firstNode || index>=section.endNode ||
            !section.curve || !section.curve->storage) return 0;
        const auto* next=index<section.endNode-1 ? node+1 : nullptr;
        const auto* previous=index>section.firstNode ? node-1 : nullptr;
        bool moved=false;
        if (distance<node->distance && previous) {node=previous;moved=true;}
        else if (node->distance<distance) {
            if (!next) return 0; // PAL would dereference a null next node.
            if (next->distance<distance) {node=next;moved=true;}
        }
        if (moved) {
            --remaining;
            if (remaining!=0) return 0; // source scratch direction is unwritten
            continue;
        }
        if (next) {
            direction[0]=next->point[0]-node->point[0];
            direction[1]=next->point[1]-node->point[1];
        } else {
            if (!previous) return 0;
            direction[0]=node->point[0]-previous->point[0];
            direction[1]=node->point[1]-previous->point[1];
        }
        const float squared=direction[0]*direction[0]+direction[1]*direction[1];
        if (!(squared>0.0f) || !std::isfinite(squared)) return 0;
        vectorNormalize2(direction,direction);
        break;
    }
    float point[2];
    vectorMultiplyAdd2(point,node->point,direction,distance);
    const float lateral[2]={direction[1],-direction[0]};
    vectorMultiplyAdd2(point,point,lateral,across);
    if (!std::isfinite(point[0]) || !std::isfinite(point[1])) return 0;
    TrackRouteLocation staged=*location;
    trackRouteUpdateLocation(route,&staged,point);
    if (!staged.node || !std::isfinite(staged.parameter) || !std::isfinite(staged.progress) ||
        !std::isfinite(staged.distance) || !std::isfinite(staged.direction[0]) ||
        !std::isfinite(staged.direction[1]) ||
        (staged.direction[0]==0.0f && staged.direction[1]==0.0f)) return 0;
    *location=staged;
    return 1;
}

// PAL208820 uses the same global route owner and literal section0. The
// native signature borrows that owner explicitly; there is no second route.
int32_t trackCoordinatePositionAtDistance(const TrackRoute* route,TrackRouteLocation* location,
    float distance,float across)
{
    return trackRoutePositionAtDistance(route,location,distance,across,0);
}

// PAL2078E8..208898: TrackPath curve construction. Direction publication
// precedes publication of this route to road preprocessing.
int32_t trackRouteBuildCurves(TrackRoute* route)
{
    route->length = route->sections[0].nominalLength;
    if(sourcePolyline(route))return std::isfinite(route->length) && route->length>0.0f;
    for (int index = 0; index < route->sectionCount; ++index) {
        TrackRouteSection* section = &route->sections[index];
        if (section->curve) continue;
        QuickSpline* curve = (QuickSpline*)malloc(sizeof(*curve));
        if (!curve) return 0;
        const QuickSplineBoundary boundary = section->closed ? QUICK_SPLINE_CLOSED : QUICK_SPLINE_EXTRAPOLATE;
        quickSplineInitialize(curve, boundary, 0, (uint16_t)section->nodeCount);
        if (!curve->storage) { free(curve); return 0; }
        section->curve = curve;
        quickSplineSetPointCount(curve, (uint16_t)section->nodeCount);
        for (int node = 0; node < section->nodeCount; ++node) {
            const TrackRouteNode* source = &route->nodes[section->firstNode + node];
            curve->points[node][0] = source->point[0];
            curve->points[node][1] = source->point[1];
            curve->points[node][2] = curve->points[node][3] = 0.0f;
            curve->pointsDirty = 1;
        }
        quickSplineCalculateLength(curve, 16);
    }
    return 1;
}

void trackRouteDispose(TrackRoute* route)
{
    for (int index = 0; index < route->sectionCount; ++index) {
        TrackRouteSection* section = &route->sections[index];
        if (section->curve) {
            quickSplineDestroy(section->curve, 3);
            section->curve = NULL;
        }
    }
}

float trackRouteDistanceDifference(const TrackRoute* route, float first, float second)
{
    if(sourcePreparedLinearDistance(route))return first-second;
    return trackWrappedDelta(route->length, first, second);
}

const TrackRouteNode* trackRouteFindNodeNearDistance(const TrackRoute* route, const float point[2], float distance)
{
    if (route->reverse) distance = route->length - distance;
    const TrackRouteNode* selected = NULL;
    float minimum = 0.0f;
    for (int section = 0; section < route->sectionCount; ++section) {
        const TrackRouteSection* range = &route->sections[section];
        for (int node = range->firstNode; node < range->endNode; ++node) {
            const TrackRouteNode* candidate = &route->nodes[node];
            const float planarDistance = trackRouteDistance2(candidate->point, point);
            const float difference = trackRouteDistanceDifference(route, candidate->distance, distance);
            const float penalty = fabsf(difference * 0.25f);
            const float score = planarDistance + penalty;
            if (!selected || score < minimum) { minimum = score; selected = candidate; }
        }
    }
    return selected;
}

void trackRouteUpdateLocation(const TrackRoute* route, TrackRouteLocation* location, const float point[2])
{
    if(sourcePolyline(route)){sourceRouteAtPoint(route,location,point);return;}
    const TrackRouteNode* node = location->node;
    if (trackRouteOwnedNodeIndex(route,node)<0 ||
        128.0f < trackRouteDistance2(point, location->point))
        node = trackRouteFindNearestNode(route, point);
    if (!node) {
        location->point[0] = point[0]; location->point[1] = point[1];
        location->progress = location->distance = 0.0f;
        location->direction[0] = 1.0f; location->direction[1] = 0.0f;
        return;
    }
    node = trackRouteFindLocalNode(route, point, node);
    if (!node) {
        // Even the nearest candidate can be invalid when a resource is
        // retiring; do not interpret its bytes as a section or spline.
        location->node=NULL;
        location->point[0]=point[0];location->point[1]=point[1];
        location->progress=location->distance=0.0f;
        location->direction[0]=1.0f;location->direction[1]=0.0f;
        return;
    }
    float minimum = trackRouteDistance2(point, node->point);
    for (int neighbor = 0; neighbor < 3; ++neighbor) {
        const int index = node->neighbors[neighbor];
        if (index >= 0 && index < route->nodeCount) {
            const TrackRouteNode* candidate = &route->nodes[index];
            if (candidate->section<0 || candidate->section>=route->sectionCount) continue;
            const float distance = trackRouteDistance2(point, candidate->point);
            if (distance < minimum) { node = candidate; minimum = distance; }
        }
    }
    TrackRouteSection* section = &route->sections[node->section];
    float parameter = location->parameter;
    if (node != location->node) {
        location->node = node;
        parameter = (float)(trackRouteOwnedNodeIndex(route,node) - section->firstNode);
    }
    const float point4[4] = {point[0], point[1], 0.0f, 0.0f};
    parameter = quickSplineFindClosestParameter(section->curve, point4, parameter, 0.05000000074505806f);
    float evaluated[4], tangent[4];
    quickSplineEvaluate(section->curve, evaluated, parameter, 0);
    quickSplineEvaluate(section->curve, tangent, parameter, 1);
    quickSplineEvaluate(section->curve, evaluated, parameter, 0);
    float direction[2];
    vectorNormalize2(direction, tangent);
    const float alongSection = evaluated[3] * section->distanceScale;
    float distance = section->startDistance + alongSection;
    if (route->reverse) {
        direction[0] = -direction[0]; direction[1] = -direction[1];
        distance = route->length - distance;
    }
    location->parameter = parameter;
    location->point[0] = point[0]; location->point[1] = point[1];
    location->direction[0] = direction[0]; location->direction[1] = direction[1];
    location->distance = distance;
    location->progress = finiteRatio(distance, route->length);
}

TrackRouteLocation* trackRouteLocationAtPoint(const TrackRoute* route, TrackRouteLocation* location, const float point[2])
{
    trackRouteLocationInitialize(location);
    trackRouteUpdateLocation(route, location, point);
    return location;
}

void trackRouteUpdateGroundLocation(const TrackRoute* route,TrackRouteLocation* location,const float point[3])
{
    if(sourcePolyline(route) && std::isfinite(point[2])) {
        sourceRouteAtPoint(route,location,point,point+2);
        return;
    }
    trackRouteUpdateLocation(route,location,point);
}

namespace {
bool sourceRoadInsideEdge(const float point[3],const float first[2],const float second[2])
{
    // Original PC inside_route_edge, conjugated from its X/-Z query to
    // native XY. Height is deliberately absent from this corridor test.
    return (first[1]-second[1])*(point[0]-second[0])<=
        (point[1]-second[1])*(first[0]-second[0]);
}
bool sourceRoadInsideQuad(const float point[3],const float first[2],const float second[2],
    const float third[2],const float fourth[2])
{
    // Coincident native terminal decision poses are not additional source
    // road area. In particular a zero-area quad cannot contain every point.
    const float area=(second[0]-first[0])*(third[1]-first[1])-
        (second[1]-first[1])*(third[0]-first[0]);
    return area!=0.0f && sourceRoadInsideEdge(point,first,second) &&
        sourceRoadInsideEdge(point,second,third) && sourceRoadInsideEdge(point,third,fourth) &&
        sourceRoadInsideEdge(point,fourth,first);
}
void sourceRoadSides(const CarRecoveryPose& pose,float left[2],float right[2])
{
    // sample_section_pose uses the same outgoing horizontal chord. These
    // are the canonical source widths already stored in native group0,
    // not another radius, tuned margin or duplicate material/route table.
    left[0]=pose.position[0]+pose.direction[1]*pose.halfWidths[1];
    left[1]=pose.position[1]-pose.direction[0]*pose.halfWidths[1];
    right[0]=pose.position[0]-pose.direction[1]*pose.halfWidths[0];
    right[1]=pose.position[1]+pose.direction[0]*pose.halfWidths[0];
}
bool sourceRoadOwnsPoint(const CarRecoveryGroup& group,int32_t sample,const float point[3])
{
    float left[2],right[2];sourceRoadSides(group.poses[sample],left,right);
    const auto same=[&](int32_t index) {
        return std::equal(group.poses[index].position,group.poses[index].position+3,group.poses[sample].position);
    };
    int32_t next=sample+1;while(next<group.poseCount && same(next))++next;
    int32_t previous=sample-1;while(previous>=0 && same(previous))--previous;
    if(next<group.poseCount) {
        float nextLeft[2],nextRight[2];sourceRoadSides(group.poses[next],nextLeft,nextRight);
        if(sourceRoadInsideQuad(point,left,right,nextRight,nextLeft))return true;
    }
    if(previous>=0) {
        float previousLeft[2],previousRight[2];sourceRoadSides(group.poses[previous],previousLeft,previousRight);
        if(sourceRoadInsideQuad(point,previousLeft,previousRight,right,left))return true;
    }
    return false;
}
}

int32_t trackSourceRoadContains(const TrackRoute* route,const CarRecoveryPointRegistry* registry,
    const CarRecoveryGroup* group,const CarRecoveryPose* pose,const float point[3])
{
    if(!route || !(route->sourceRoadFlags&2u) || !group || group->category!=0 || !pose || !point)return 0;
    bool owned=false;
    if(registry)for(size_t index=0;index<registry->groupCount;++index)if(registry->groups+index==group){owned=true;break;}
    const int32_t sample=owned?carRecoveryOwnedPoseIndex(group,pose):-1;
    hp2::Require(registry && registry->route==route && sample>=0 && group->id>=0 && group->id<route->sectionCount,
        "Source road containment has a foreign route/group/pose owner");
    return sourceRoadOwnsPoint(*group,sample,point);
}

int32_t trackSourceGroundRoad(const TrackRoute* route,const CarRecoveryPointRegistry* registry,
    const float point[3],TerrainSurface* terrain,const CarRecoveryGroup** group,
    const CarRecoveryPose** pose)
{
    if(!route || !registry || registry->route!=route || !group || !pose || !point ||
       !sourcePolyline(route) || !route->nativePreparedPaths || route->nativePreparedInputVersion<52u ||
       !std::isfinite(point[0]) || !std::isfinite(point[1]) || !std::isfinite(point[2]))return 0;
    // Banked roads and different floors can occupy the same XY corridor.
    // Lateral distance to a centre line is not evidence of floor ownership.
    // Use the body's existing physical support when available (also while
    // airborne), otherwise its actual height. Neither owner is modified.
    double height=point[2];
    if(terrain && terrain->topology && terrain->topology->importedGroundCount) {
        const float supportPoint[4]{point[0],point[1],point[2],1.0f};
        if(const auto* ground=terrainSurfaceImportedGround(terrain,supportPoint)) {
            if(ground->normal[2]!=0.0f) {
                const double z=ground->corners[0][2]-(double(ground->normal[0])*(point[0]-ground->corners[0][0])+
                    double(ground->normal[1])*(point[1]-ground->corners[0][1]))/ground->normal[2];
                if(std::isfinite(z))height=z;
            }
        }
    }
    const auto* preferred=*group;
    const CarRecoveryGroup* selectedGroup=nullptr;const CarRecoveryPose* selectedPose=nullptr;
    double closest=std::numeric_limits<double>::max();
    for(size_t g=0;g<registry->groupCount;++g) {
        const auto& candidate=registry->groups[g];
        if(candidate.category!=0 || candidate.id<0 || candidate.id>=route->sectionCount)continue;
        const auto& section=route->sections[candidate.id];
        for(int32_t n=0;n+1<section.nodeCount;++n) {
            const auto* first=carRecoverySourceAnchor(registry,candidate.id,n);
            const auto* next=carRecoverySourceAnchor(registry,candidate.id,n+1);
            if(!first || !next)continue;
            float left[2],right[2],nextLeft[2],nextRight[2];
            sourceRoadSides(*first,left,right);sourceRoadSides(*next,nextLeft,nextRight);
            if(!sourceRoadInsideQuad(point,left,right,nextRight,nextLeft))continue;
            const double x=double(point[0])-first->position[0],y=double(point[1])-first->position[1];
            const double along=x*first->direction[0]+y*first->direction[1];
            const double across=x*first->direction[1]-y*first->direction[0];
            const double z=first->position[2]+along*first->gradeAlong+across*first->gradeAcross;
            const double error=std::fabs(height-z);
            if(!(error<closest || (error==closest && &candidate==preferred && selectedGroup!=preferred)))continue;
            closest=error;selectedGroup=&candidate;selectedPose=first;
            // Return a real dense native pose within this same finite source
            // segment. Do not select another crossing of the section.
            const auto a=carRecoveryOwnedPoseIndex(&candidate,first),b=carRecoveryOwnedPoseIndex(&candidate,next);
            if(a>=0 && b>a) {
                double nearest=std::numeric_limits<double>::max();
                for(int32_t p=a;p<=b;++p) {
                    const auto& dense=candidate.poses[p];
                    const double dx=double(point[0])-dense.position[0],dy=double(point[1])-dense.position[1];
                    const double distance=dx*dx+dy*dy;
                    if(distance<nearest){nearest=distance;selectedPose=&dense;}
                }
            }
        }
    }
    if(!selectedGroup)return 0;
    *group=selectedGroup;*pose=selectedPose;return 1;
}

void trackRouteUpdateGroundLocationOnRoad(const TrackRoute* route,TrackRouteLocation* location,
    const float point[3],const CarRecoveryPointRegistry* registry,
    const CarRecoveryGroup* group,const CarRecoveryPose* pose)
{
    if(sourcePolyline(route) && group && group->category==0 && pose) {
        hp2::Require(registry && registry->route==route,"Imported progress road belongs to another route");
        bool owned=false;for(size_t i=0;i<registry->groupCount;++i)if(registry->groups+i==group){owned=true;break;}
        const auto sample=carRecoveryOwnedPoseIndex(group,pose);
        hp2::Require(owned && sample>=0 && group->id>=0 && group->id<route->sectionCount,
            "Imported progress has a foreign retained source road/pose");
        // PC construct_route first keeps a containing current/adjacent
        // sample corridor; sample_race_progress then uses that retained
        // section. A global nearest branch can be spatially closer while
        // tens of metres ahead in lap coordinate. Only actual live-car
        // callers supply this owner; marker/site queries remain unowned.
        if(sourceRoadOwnsPoint(*group,sample,point) &&
            sourceRouteAtPoint(route,location,point,point+2,group->id))return;
    }
    // No selected future branch is invented at a section endpoint. Outside
    // the retained corridor, and for every stock/unowned query, preserve
    // the existing location/recovery algorithm and arithmetic order.
    trackRouteUpdateGroundLocation(route,location,point);
}

void trackRouteRelocate(const TrackRoute* route, TrackRouteLocation* location, const float point[2], float distance)
{
    location->node = NULL;
    const TrackRouteNode* node = trackRouteFindNodeNearDistance(route, point, distance);
    if (node) trackRouteUpdateLocation(route, location, node->point);
    trackRouteUpdateLocation(route, location, point);
}

// Native resource storage for the proved PAL207B28 TrackPath loader.
// Source sections/nodes retain their authored order; wider host pointers
// and owned spline arrays replace the relocated32-bit resource references.
namespace hp2 {
namespace {
float real(const std::uint8_t* bytes)
{
    const auto bits = ReadU32(bytes);
    float value;
    std::memcpy(&value, &bits, sizeof(value));
    Require(std::isfinite(value), "Route contains a non-finite coordinate or parameter");
    return value;
}

std::int16_t half(const std::uint8_t* bytes)
{
    const auto bits = ReadU16(bytes);
    std::int16_t value;
    std::memcpy(&value, &bits, sizeof(value));
    return value;
}
} // namespace

TrackRouteData::TrackRouteData(const std::vector<std::uint8_t>& track, bool reverse,
    const NativeTrackWorldFrame& frame)
{
    Chunk sectionChunk{}, nodeChunk{},sourceChunk{},driveChunk{};
    bool found = false;
    for (const auto& root : ReadChunks(track)) {
        if(root.id==0x34804u) {
            Require(!driveChunk.id,"Track repeats its source Drive Path owner");
            driveChunk=root;
        }
        if (root.id != 0x80034147u) continue;
        Require(!found, "Track repeats its route container");
        found = true;
        for (const auto& chunk : ReadChunks(track, root.payloadOffset, root.size)) {
            if (chunk.id == 0x34148u) {
                Require(sectionChunk.id == 0, "Route repeats its section array");
                sectionChunk = chunk;
            } else if (chunk.id == 0x34149u) {
                Require(nodeChunk.id == 0, "Route repeats its node array");
                nodeChunk = chunk;
            } else if(chunk.id==0x3414au) {
                Require(!sourceChunk.id,"Route repeats its versioned source-road overlay");sourceChunk=chunk;
            }
        }
    }
    Require(found && sectionChunk.id && nodeChunk.id, "Track is missing its route arrays");
    Require(sectionChunk.size && sectionChunk.size % 40 == 0,
            "Route section array contains a partial record");
    Require(nodeChunk.size && nodeChunk.size % 20 == 0,
            "Route node array contains a partial record");
    const std::size_t sectionCount = sectionChunk.size / 40;
    const std::size_t nodeCount = nodeChunk.size / 20;
    Require(sectionCount <= 128 && nodeCount <= std::numeric_limits<std::int16_t>::max(),
            "Route exceeds its original index range");
    sections_.resize(sectionCount);
    nodes_.resize(nodeCount);
    for (std::size_t index = 0; index < sectionCount; ++index) {
        const auto* encoded = track.data() + sectionChunk.payloadOffset + index * 40;
        auto& section = sections_[index];
        section.flags = encoded[0];
        std::memcpy(&section.closed, encoded + 1, 1);
        section.firstNode = half(encoded + 2);
        section.endNode = half(encoded + 4);
        section.nodeCount = half(encoded + 6);
        section.startDistance = real(encoded + 8);
        section.nominalLength = real(encoded + 12);
        section.distanceScale = real(encoded + 16);
        for (int lane = 0; lane < 4; ++lane) section.endpoints[lane] = real(encoded + 20 + lane * 4);
        Require(section.firstNode >= 0 && section.endNode >= section.firstNode &&
                static_cast<std::size_t>(section.endNode) <= nodeCount &&
                section.nodeCount >= 2 &&
                static_cast<std::size_t>(section.firstNode) + section.nodeCount <= nodeCount,
                "Route section references nodes outside its array");
    }
    for (std::size_t index = 0; index < nodeCount; ++index) {
        const auto* encoded = track.data() + nodeChunk.payloadOffset + index * 20;
        auto& node = nodes_[index];
        node.point[0] = real(encoded);
        node.point[1] = real(encoded + 4);
        frame.Point(node.point);
        std::memcpy(&node.section, encoded + 8, 1);
        node.flags = encoded[9];
        Require(node.section >= 0 && static_cast<std::size_t>(node.section) < sectionCount,
                "Route node references an unknown section");
        for (int link = 0; link < 3; ++link) {
            node.neighbors[link] = half(encoded + 10 + link * 2);
            Require(node.neighbors[link] == -1 || (node.neighbors[link] >= 0 &&
                    static_cast<std::size_t>(node.neighbors[link]) < nodeCount),
                    "Route node references an unknown neighbor");
        }
        node.distance = real(encoded + 16);
    }
    route_.reverse = reverse ? 1 : 0;
    route_.sectionCount = static_cast<std::int32_t>(sectionCount);
    route_.sections = sections_.data();
    route_.nodeCount = static_cast<std::int32_t>(nodeCount);
    route_.nodes = nodes_.data();
    if(sourceChunk.id) {
        const auto* bytes=track.data()+sourceChunk.payloadOffset;
        Require(sourceChunk.size>=24 && ReadU32(bytes)==0x31524350u &&
            (ReadU32(bytes+4)==1u || ReadU32(bytes+4)==2u),
            "Unsupported PCR1 continuous-road version");
        const bool explicitBanks=ReadU32(bytes+4)==2u;
        const size_t headerSize=explicitBanks?32u:24u;
        const auto flags=ReadU32(bytes+8);
        Require(sourceChunk.size>=headerSize && (flags&3u)==3u &&
            (explicitBanks ? ((flags&16u) && !(flags&~23u)) : !(flags&~15u)) &&
            ReadU32(bytes+12)==nodeCount && ReadU32(bytes+16)==sectionCount &&
            ReadU32(bytes+20)==20u && sourceChunk.size==headerSize+nodeCount*20u+sectionCount*4u,
            "Unsupported or inconsistent PCR1 continuous-road overlay");
        if(explicitBanks) {
            const auto first=ReadU32(bytes+24),count=ReadU32(bytes+28);
            Require(first>=50u && first>=sectionCount && first<255u &&
                count && count<=(255u-first)/2u,
                "PCR1 traffic banks overlap ground roads or exceed byte group IDs");
            route_.sourceTrafficFirst=static_cast<int32_t>(first);
            route_.sourceTrafficCount=static_cast<int32_t>(count);
        }
        sourceNodes_.resize(nodeCount);sourceSectionUseCounts_.resize(sectionCount);
        for(std::size_t i=0;i<nodeCount;++i) {
            const auto* row=bytes+headerSize+i*20;auto& source=sourceNodes_[i];
            source.elevation=real(row);source.leftWidth=real(row+4);source.rightWidth=real(row+8);
            source.preferredAcross=real(row+12);source.targetSpeed=real(row+16);
            Require(source.leftWidth>=0.0f && source.rightWidth<=0.0f && source.targetSpeed>0.0f && source.targetSpeed<=255.0f,
                "PCR1 source widths/speed are outside their native adapter domain");
            if(frame.reflectLegacyY) {
                const auto left=source.leftWidth;source.leftWidth=-source.rightWidth;source.rightWidth=-left;
                source.preferredAcross=-source.preferredAcross;
            }
        }
        for(std::size_t i=0;i<sectionCount;++i) {
            sourceSectionUseCounts_[i]=ReadU32(bytes+headerSize+nodeCount*20+i*4);
            const auto& range=sections_[i];
            const bool descending=explicitBanks && (range.flags&2u);
            for(std::int32_t n=range.firstNode;n+1<range.endNode;++n)
                Require(descending?nodes_[n].distance>nodes_[n+1].distance:nodes_[n].distance<nodes_[n+1].distance,
                    "PCR1 section progress disagrees with its authored monotonic direction");
        }
        route_.sourceRoadFlags=ReadU32(bytes+8);route_.sourceRoadNodes=sourceNodes_.data();
        // PC reverse layouts are independently authored resources. Their
        // points already run in the requested direction; do not flip again.
        if(route_.sourceRoadFlags&4u)route_.reverse=0;
        route_.sourceSectionUseCounts=sourceSectionUseCounts_.data();
        route_.sourceReflectLegacyY=frame.reflectLegacyY?1:0;
        sourceSectionEndpoints_.resize(sectionCount*2u);
        sourceNodeArc_.resize(nodeCount);
        const auto coincident=[](const float* a,const float* b) {
            return std::fabs(a[0]-b[0])<1.0f && std::fabs(a[1]-b[1])<1.0f && std::fabs(a[2]-b[2])<1.0f;
        };
        for(std::size_t section=0;section<sectionCount;++section) {
            const auto& range=sections_[section];float ends[2][3];
            sourceNodePosition(&route_,static_cast<int32_t>(section),0,ends[0]);
            sourceNodePosition(&route_,static_cast<int32_t>(section),range.nodeCount-1,ends[1]);
            for(int side=0;side<2;++side) {
                std::size_t endpoint=0;
                for(;endpoint<sourceEndpoints_.size();++endpoint)
                    if(coincident(sourceEndpoints_[endpoint].point,ends[side]))break;
                if(endpoint==sourceEndpoints_.size()) {
                    TrackSourceEndpoint vertex{};std::copy_n(ends[side],3,vertex.point);sourceEndpoints_.push_back(vertex);
                }
                sourceSectionEndpoints_[section*2u+static_cast<size_t>(side)]=static_cast<int32_t>(endpoint);
            }
            // The release visits every existing endpoint after inserting the
            // two representatives; proximity is not a transitive union-find.
            for(auto& endpoint:sourceEndpoints_)if(coincident(endpoint.point,ends[0]) || coincident(endpoint.point,ends[1])) {
                Require(endpoint.count<8,"Source path endpoint exceeds its eight authored section candidates");
                endpoint.sections[endpoint.count++]=static_cast<int32_t>(section);
            }
            float arc=0;sourceNodeArc_[range.firstNode]=0;
            for(int32_t n=1;n<range.nodeCount;++n) {
                float a[3],b[3];sourceNodePosition(&route_,static_cast<int32_t>(section),n-1,a);
                sourceNodePosition(&route_,static_cast<int32_t>(section),n,b);
                arc+=std::sqrt(sourceSquaredDistance(a,b));sourceNodeArc_[range.firstNode+n]=arc;
            }
        }
        route_.sourceEndpointCount=static_cast<int32_t>(sourceEndpoints_.size());
        route_.sourceEndpoints=sourceEndpoints_.data();route_.sourceSectionEndpoints=sourceSectionEndpoints_.data();
        route_.sourceNodeArc=sourceNodeArc_.data();
        route_.nativePreparedPaths=frame.nativePreparedPaths?1:0;
        route_.nativePreparedInputVersion=frame.nativePreparedInputVersion;
        if(route_.nativePreparedPaths) {
            const auto metadataVersion=[&](const Chunk& chunk) {
                Require(chunk.size%24u==0,"Traffic bank metadata has a partial typed record");
                uint32_t version=30u;for(size_t p=chunk.payloadOffset;p<chunk.payloadOffset+chunk.size;p+=24u) {
                    const auto* row=track.data()+p;if(ReadU32(row+8)==hashString("TrafficZoneInputVersion")) {
                        const uint32_t authored=ReadU32(row+12);
                        Require(version==30u&&(authored==31u||authored==32u),"Traffic bank metadata repeats an unsupported input version");version=authored;
                    }
                }return version;
            };
            bool hasTraffic31=false,hasTraffic32=false;
            for(const auto& chunk:ReadChunks(track))if(chunk.id==0x34146u) {
                const auto version=metadataVersion(chunk);hasTraffic31|=version==31u;hasTraffic32|=version==32u;
            }
            Require(!hasTraffic32||hasTraffic31,"Traffic bank input32 has no preserved input31 table");
            const uint32_t selectedTrafficInput=hasTraffic32&&frame.nativePreparedInputVersion>=32u?32u:
                hasTraffic31&&frame.nativePreparedInputVersion>=31u?31u:30u;
            const int first=(route_.sourceRoadFlags&16u)?route_.sourceTrafficFirst:50;
            const int opposite=(route_.sourceRoadFlags&16u)?first+route_.sourceTrafficCount:(route_.sourceRoadFlags&8u)?70:60;
            std::array<bool,255> groups{};
            const bool authoredTraffic=TrackHasNativeTrafficWaypoints(track);unsigned tables=0;
            for(const auto& chunk:ReadChunks(track))if(chunk.id==0x34121u) {
              Require(++tables==1u || (authoredTraffic && (tables==2u || (tables==3u&&hasTraffic31) ||
                    (tables==4u&&hasTraffic32))),"Prepared traffic repeats an unversioned recovery table");
              // The primary table owns IDs/counts for every replay version.
              // CarRecoveryData validates/selects the explicit traffic-only
              // override into its single decoded owner after route loading.
              if(tables!=1u)continue;
              for(size_t p=chunk.payloadOffset;p<chunk.payloadOffset+chunk.size;) {
                Require(chunk.payloadOffset+chunk.size-p>=1064,"Prepared traffic count has a partial group header");
                const auto* row=track.data()+p;const auto count=ReadU32(row+16);const int id=half(row+10);
                Require(count && count<=(chunk.payloadOffset+chunk.size-p-1064)/112u,"Prepared traffic count has a partial group array");
                if(ReadU32(row+12)==1u){Require(id>=0 && id<255 && !groups[id],"Prepared traffic repeats a group ID");groups[id]=true;}
                p+=1064u+count*112u;
              }
            }
            int count=0;while(first+count<opposite && groups[first+count])++count;
            Require(count>0 && opposite+count<=255,"Prepared traffic has no actual contiguous forward bank");
            for(int i=0;i<count;++i)Require(groups[opposite+i],"Prepared traffic has no actual paired bank");
            for(int i=0;i<255;++i)if(groups[i])Require((i>=first && i<first+count)||(i>=opposite && i<opposite+count),
                "Prepared traffic contains a noncontiguous bank owner");
            route_.nativeTrafficFirst[0]=opposite;route_.nativeTrafficFirst[1]=first;route_.nativeTrafficCount=count;
            // Only the explicit native30 imported zone table owns these
            // replacement traffic bands. PRIMARY/PCR retain old replay IDs.
            bool zoneSchema=false,zoneBanks=false;
            int zoneFirst=0,zoneOpposing=0,zoneCount=0;
            Require(!hasTraffic31||tables==(hasTraffic32?4u:3u),"Traffic bank input31/32 has no separate standard native table");
            for(const auto& chunk:ReadChunks(track))if(chunk.id==0x34146u && metadataVersion(chunk)==selectedTrafficInput)
              for(size_t p=chunk.payloadOffset;p<chunk.payloadOffset+chunk.size;p+=24u) {
                const auto* record=track.data()+p;const auto key=ReadU32(record+8);
                if(key==hashString("TrafficZoneSchemaV1")) {
                    Require(!zoneSchema && ReadU32(record+12)==1u,"Traffic zones repeat or have an unsupported schema");
                    zoneSchema=true;
                } else if(key==hashString("TrafficZoneBanks")) {
                    Require(!zoneBanks,"Traffic zones repeat their native bank owner");zoneBanks=true;
                    zoneFirst=static_cast<int>(ReadU32(record+12));zoneOpposing=static_cast<int>(ReadU32(record+16));
                    zoneCount=static_cast<int>(ReadU32(record+20));
                }
              }
            Require(zoneSchema==zoneBanks,"Traffic zones have incomplete native bank metadata");
            if(zoneSchema) {
                Require(TrackNativeTrafficWaypointVersion(track)==4u && zoneCount>0 &&
                    zoneFirst>=route_.sectionCount && zoneOpposing==zoneFirst+zoneCount && zoneOpposing+zoneCount<=255,
                    "Traffic zone banks overlap ground or exceed native byte group IDs");
                if(frame.nativePreparedInputVersion>=30u && frame.nativeAuthoredTrafficWaypoints) {
                    route_.nativeTrafficFirst[1]=zoneFirst;route_.nativeTrafficFirst[0]=zoneOpposing;
                    route_.nativeTrafficCount=zoneCount;
                }
            }
        }
    }
    if(driveChunk.id) {
        const auto* bytes=track.data()+driveChunk.payloadOffset;
        Require(sourceChunk.id && driveChunk.size>=48 && ReadU32(bytes)==0x31504450u &&
            ReadU32(bytes+4)==1u && ReadU32(bytes+12)==16u && ReadU32(bytes+16)==20u &&
            ReadU32(bytes+20)==1u && !ReadU32(bytes+24) && !ReadU32(bytes+28) && ReadU32(bytes+44)<=1u,
            "Unsupported source Drive Path header");
        const auto count=ReadU32(bytes+8);
        Require(count>=2u && count<=static_cast<uint32_t>(std::numeric_limits<int32_t>::max()) &&
            count==(driveChunk.size-48u)/16u && (driveChunk.size-48u)%16u==0u,
            "Source Drive Path contains a partial or invalid point array");
        sourceDrivePoints_.resize(count);
        for(size_t i=0;i<count;++i) {
            auto& point=sourceDrivePoints_[i];const auto* record=bytes+48+i*16;
            for(unsigned axis=0;axis<3;++axis)point.position[axis]=real(record+axis*4);
            frame.Point(point.position);
            point.cumulativeDistance=real(record+12);
            Require(point.cumulativeDistance>=0.0f &&
                (!i || point.cumulativeDistance>=sourceDrivePoints_[i-1].cumulativeDistance),
                "Source Drive Path distances are not monotonic");
        }
        route_.sourceDriveOpenLength=real(bytes+32);
        route_.sourceDriveCyclicLength=real(bytes+36);
        const float closing=real(bytes+40);
        Require(sourceDrivePoints_.front().cumulativeDistance==0.0f &&
            sourceDrivePoints_.back().cumulativeDistance==route_.sourceDriveOpenLength &&
            closing>=0.0f && route_.sourceDriveOpenLength<=route_.sourceDriveCyclicLength,
            "Source Drive Path length disagrees with its cumulative distances");
        route_.sourceDrivePointCount=static_cast<int32_t>(count);
        route_.sourceDrivePoints=sourceDrivePoints_.data();
        route_.sourceDriveCircuit=static_cast<int32_t>(ReadU32(bytes+44));
    }
    if (!trackRouteBuildCurves(&route_)) {
        trackRouteDispose(&route_);
        throw std::bad_alloc();
    }
}

TrackRouteData::~TrackRouteData()
{
    trackRouteDispose(&route_);
}

} // namespace hp2
