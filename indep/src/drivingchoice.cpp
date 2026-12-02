#include "indep/inc/DrivingChoice.hpp"
#include "indep/inc/TrackRoute.hpp"
#include "indep/inc/AICarController.hpp"
#include "bware/inc/bMath.hpp"
#include <math.h>
#include <vector>
#include <limits>
#include <algorithm>
#include <array>
#include "indep/inc/World.hpp"
#include "indep/inc/Collision.hpp"
#include "indep/inc/CarState.hpp"
#include "indep/inc/eMath.hpp"
#include "indep/inc/Pursuit.hpp"
#include "indep/inc/SpikeStrip.hpp"
#include "indep/inc/TrafficDriver.hpp"

static int32_t driverLaneNearestFollowingPointOwned(const DriverLanePoints* points,
    const float position[2],int32_t first,bool exactSourcePoints);

void driverAIGoalSet(DriverAIGoal* goal,int32_t kind,CarMovement* target,int32_t parameter)
{
    if((driverAIGoalUsesRoad(kind)&&!target)||(driverAIGoalUsesTarget(kind)&&target)){
        goal->kind=kind;goal->target=target;goal->parameter=parameter;
    }
}

int32_t driverAILaneForClass(int32_t selector,int32_t vehicleClass)
{
    return vehicleClass*2+(selector-1);
}

int32_t driverLaneSelectorForIndex(int32_t lane)
{
    return lane%2+1;
}

void driverLaneAdjustLateral(float* lateral,int32_t mode,const CarRecoveryPose* pose,
    int32_t lane,int32_t keepInside,float maximumStep,float halfExtent)
{
    if(mode==3)*lateral=*lateral+maximumStep;
    else if(mode==2)*lateral=*lateral-maximumStep;
    else if(*lateral<0.0f){
        if(maximumStep < -*lateral)*lateral=*lateral+maximumStep;
        else *lateral=0.0f;
    }else if(maximumStep < *lateral)*lateral=*lateral-maximumStep;
    else *lateral=0.0f;
    float lower,upper;
    if(keepInside){
        lower=(1.0f-pose->halfWidths[0])+halfExtent;
        upper=(pose->halfWidths[1]-1.0f)-halfExtent;
    }else{
        lower=-pose->halfWidths[0];
        upper=pose->halfWidths[1];
    }
    const float authored=driverLaneGeometryAuthoredLateral(pose,lane);
    lower=lower-authored;
    upper=upper-authored;
    *lateral=minimumFinite(upper,maximumFinite(*lateral,lower));
}

float driverLaneOutsideRoad(const CarRecoveryPose* pose,float across)
{
    if(0.0f<across)return across-pose->halfWidths[1];
    return -(across+pose->halfWidths[0]);
}


int32_t driverLaneGoalAllowed(const DriverAIGoal* goal,const DriverAIRoadState* road,
    DriverAIPerception* perception,int32_t vehicleClass)
{
    if(driverAIGoalUsesRoad(goal->kind)){
        const int32_t id=driverAIRoadEmpty(road)?-1:road->group->id;
        const TrackRoute* route=perception && perception->movement ?
            perception->movement->bindings.route:nullptr;
        if(route && (route->sourceRoadFlags&2u)){
            // Imported ground IDs are not restricted to the PAL0..49 bank.
            // PCR1 owns both the group category and the disjoint traffic
            // intervals; a ground section50 must retain its authored lanes.
            if(id<0)return 0;
            if(road->group->category==0 && id<route->sectionCount){
                const int32_t lane=driverAILaneForClass(goal->kind,vehicleClass);
                return (road->group->laneFlags[lane]&3u)!=0;
            }
            const int32_t first=trackRouteTrafficGroupFirst(route,1);
            const int32_t end=trackRouteTrafficGroupFirst(route,0)+trackRouteTrafficGroupCount(route);
            if(road->group->category!=1 || id<first || id>=end)return 0;
            if(route->nativePreparedInputVersion>=30u && (road->group->nativeAuthoredTrafficProfiles&2))return 0;
            if(route->nativePreparedInputVersion>=30u && road->group->nativeAuthoredTrafficProfiles && goal->kind>=1 && goal->kind<=2) {
                const int32_t lane=driverAILaneForClass(goal->kind,vehicleClass);
                return lane>=0 && lane<20 && (road->group->laneFlags[lane]&3u)!=0;
            }
            return goal->kind==1;
        }
        if((uint32_t)id<50u){
            const int32_t lane=driverAILaneForClass(goal->kind,vehicleClass);
            return (road->group->laneFlags[lane]&3u)!=0;
        }
        const uint32_t trafficEnd=static_cast<uint32_t>(trackRouteTrafficGroupFirst(route,0)+
            trackRouteTrafficGroupCount(route));
        if((uint32_t)(id-50)<trafficEnd-50u)return goal->kind==1;
        return 0;
    }
    return driverAIGoalUsesTarget(goal->kind)&&driverPerceptionFind(perception,goal->target)!=NULL;
}

int32_t driverLaneGoalsMatch(const DriverAIGoal* first,const DriverAIGoal* second)
{
    if(driverAIGoalUsesTarget(first->kind))
        return first->target==second->target&&first->kind==second->kind;
    return first->kind==second->kind;
}
#include "indep/inc/World.hpp"
#include "indep/inc/Replay.hpp"
// Full PAL241B88..241C00. The native target is the same Car's movement
// view; its encoded identity is the source signed driver-number byte.
void driverAIGoalSnapshot(DriverAIGoal* goal,const World* world,ReplaySnapshot* snapshot)
{
    replaySnapshotBeginSection(snapshot,nullptr,"DrivingChoice");
    replaySnapshotMoveData(snapshot,&goal->kind,1,-1,0);
    Car* car=goal->target?goal->target->bindings.owner:nullptr;
    worldSnapshotCarPointer(world,snapshot,&car);
    if(snapshot->restoring)goal->target=car?car->Movement():nullptr;
    replaySnapshotMoveData(snapshot,&goal->parameter,1,4,0);
    replaySnapshotEndSection(snapshot);
}

#include "indep/inc/AIPlan.hpp"
#include "indep/inc/CarCollisionDetect.hpp"
#include "indep/inc/Pursuit.hpp"
#include "indep/inc/CarDriver.hpp"
#include "indep/inc/Player.hpp"
#include "indep/inc/TrackPath.hpp"
CarDriverResult driverLaneBuildPointRange(DriverLanePoints* points,const DriverAIRoadState* road,
    const CarRecoveryPose* last)
{
    points->count=0;
    if(driverAIRoadEmpty(road)||!last || road->lane<0 || road->lane>=21)
        return CAR_DRIVER_MISSING_ROAD;
    const CarRecoveryGroup* group=road->group;
    const int32_t first=carRecoveryOwnedPoseIndex(group,road->recovery.recoveryPose);
    const int32_t finish=carRecoveryOwnedPoseIndex(group,last);
    if(first<0||first>=group->poseCount||finish<0||finish>=group->poseCount)return CAR_DRIVER_MISSING_ROAD;
    for(int32_t index=first;index<=finish&&points->count<DRIVER_COMMAND_CAPACITY;++index){
        DriverLanePoint* point=&points->points[points->count++];
        point->road.group=group;point->road.pose=&group->poses[index];point->lane=road->lane;
        point->lateralDelta=0.0f;point->changedConnection=0;
    }
    return CAR_DRIVER_OK;
}
#include "indep/inc/CameraMover.hpp"
static bool driverLaneSourceOrderedContext(const DriverAIBase* driver)
{
    const auto* route=driver->physics.movement->bindings.route;
    if(!(route->sourceRoadFlags&2u))return false;
    if(!route->nativePreparedPaths)return driver->kind==CAR_DRIVER_AI;
    // Only the path geometry is shared with police. Its PS2 action/goal
    // selection remains owned by CopDriver.
    return route->nativePreparedInputVersion>=58u &&
        (driver->kind==CAR_DRIVER_AI || driver->kind==CAR_DRIVER_COP);
}
static bool driverLanePreparedSourceContext(const DriverAIBase* driver)
{
    return driver->physics.movement->bindings.route->nativePreparedPaths &&
        driverLaneSourceOrderedContext(driver);
}
static float authoredLateral(const DriverLanePoint* point)
{
    return (float)((int32_t)point->road.pose->laneOffsetsQuantized[point->lane]*256)*0.0000152587890625f;
}
static float distanceXY(const float first[2],const float second[2])
{
    const float x=first[0]-second[0];
    const float y=first[1]-second[1];
    const float xx=x*x;
    const float yy=y*y;
    return sqrtf(xx+yy);
}
namespace {
struct SourceTrafficCommandPoint {
    DriverSourceRoadSample sample{};
    CarRecoverySelection road{};
    float position[4]{};
    float right[2]{};
    int offset{};
};
struct SourceTrafficCommandPoints {
    std::array<SourceTrafficCommandPoint,DRIVER_COMMAND_CAPACITY> points{};
    int count{};
};
// The PC traffic path owns direction at every connected section. Native REC
// indices always increase in authored forward order and cannot represent a
// car travelling against it. These are transient source samples; command road
// references still point at the single resource-owned recovery graph.
static SourceTrafficCommandPoints sourceTrafficCommandPoints(const DriverAIBase* driver,int selector)
{
    SourceTrafficCommandPoints result;
    const auto* traffic=driver->owner.traffic;const auto& path=traffic->source.path;
    const auto* registry=driver->physics.movement->bindings.recoveryPoints;
    DriverSourcePathView view{};if(!trackSourcePathView(&path,&view))return result;
    float distance=0;const float range=driverPlanningDistance(&driver->physics);
    const float* previous=driver->physics.movement->bindings.state->position;
    for(int offset=std::max(-2,view.minimumOffset);offset<view.length && result.count<DRIVER_COMMAND_CAPACITY;++offset) {
        SourceTrafficCommandPoint point;TrackSourcePathFrame frame{};
        if(!trafficDriverSourceNavigationSample(traffic,offset,selector,point.position) ||
           !trackSourcePathLocate(&path,offset,&frame) || !trackSourcePathSample(&path,offset,&point.sample))continue;
        point.position[3]=1;
        point.offset=offset;float own[3];
        if(!trafficDriverSourceNavigationSample(traffic,offset,1,own))continue;
        const float width=std::hypot(own[0]-point.sample.rawCenter[0],own[1]-point.sample.rawCenter[1]);
        if(!(width>0))continue;
        point.right[0]=(own[0]-point.sample.rawCenter[0])/width;point.right[1]=(own[1]-point.sample.rawCenter[1])/width;
        point.road.pose=carRecoverySourceAnchor(registry,frame.section,frame.node);
        for(size_t g=0;g<registry->groupCount;++g)if(registry->groups[g].category==0 && registry->groups[g].id==frame.section)point.road.group=&registry->groups[g];
        if(carRecoveryOwnedPoseIndex(point.road.group,point.road.pose)<0)break;
        if(result.count && std::equal(point.position,point.position+3,result.points[result.count-1].position))continue;
        if(offset>=0){distance+=driverCommandDistanceThree(previous,point.position);previous=point.position;}
        result.points[result.count++]=point;
        previous=offset>=0?result.points[result.count-1].position:previous;
        if(offset>=0 && distance>=range && result.count>=5)break;
    }
    return result;
}
static int sourceTrafficContinuation(const SourceTrafficCommandPoints& points,const DriverCommand* command)
{
    if(!command->count)return 0;
    const auto& last=command->points[command->count-1];
    for(int i=0;i<points.count;++i)if(points.points[i].road.group==last.road.group && points.points[i].road.pose==last.road.pose) {
        const auto* at=points.points[i].position;
        if(i>0) {
            const auto* prior=points.points[i-1].position;float projection=0;
            for(int axis=0;axis<3;++axis)projection+=(last.position[axis]-at[axis])*(at[axis]-prior[axis]);
            if(projection<0)return i;
        }
        return i+1;
    }
    return points.count; // Retained native prefix already extends past this window.
}
static CarDriverResult sourceTrafficBuildRoad(DriverCommand* command,const DriverAIRoadState* road,DriverAIBase* driver,
    int mode=1,int keepInside=1,const DriverAIPerception* perception=nullptr)
{
    const auto points=sourceTrafficCommandPoints(driver,driverLaneSelectorForIndex(road->lane));
    const float* current=command->count?command->points[command->count-1].position:driver->physics.movement->bindings.state->position;
    double best=std::numeric_limits<double>::infinity();float lateral=0;
    for(int i=1;i<points.count;++i) {
        const auto& a=points.points[i-1];const auto& b=points.points[i];double length=0,projection=0;
        if(!command->count && (a.offset < -1 || a.offset > 0))continue;
        for(int axis=0;axis<3;++axis){const double d=double(b.position[axis])-a.position[axis];length+=d*d;projection+=(double(current[axis])-a.position[axis])*d;}
        if(!(length>0))continue;
        const float t=static_cast<float>(std::clamp(projection/length,0.0,1.0));double distance=0;
        float delta[3];for(int axis=0;axis<3;++axis){delta[axis]=current[axis]-(a.position[axis]+t*(b.position[axis]-a.position[axis]));distance+=double(delta[axis])*delta[axis];}
        if(distance<best){best=distance;lateral=delta[0]*b.right[0]+delta[1]*b.right[1];}
    }
    // PC traffic's normal navigation target is its authored half-road.
    // Carrying a collision displacement into a new normal command makes
    // that command itself remain on the opposing half. The physical mover
    // still owns the car's actual error and return to the requested line.
    if(mode==0 && !command->count)lateral=0;
    const float step=driverLaneLateralStep(driver,road,mode);
    const float body=perception?perception->lateralExtent:driver->perception.lateralExtent;
    for(int i=sourceTrafficContinuation(points,command);i<points.count && command->count<DRIVER_COMMAND_CAPACITY;++i) {
        const auto& point=points.points[i];
        float across=lateral;
        if(point.offset>=0) {
            if(mode==3)across+=step;else if(mode==2)across-=step;
            else if(across<0)across=std::min(0.0f,across+step);else across=std::max(0.0f,across-step);
            const auto project=[&](const float* edge){return (edge[0]-point.position[0])*point.right[0]+(edge[1]-point.position[1])*point.right[1];};
            const float a=project(point.sample.boundary12),b=project(point.sample.boundary15),margin=keepInside?1.0f+body:0.0f;
            across=minimumFinite(std::max(a,b)-margin,maximumFinite(across,std::min(a,b)+margin));lateral=across;
        }
        float position[4]{point.position[0]+across*point.right[0],point.position[1]+across*point.right[1],point.position[2],1};
        if(command->count && std::equal(position,position+3,command->points[command->count-1].position))continue;
        // An ordered PC section can make a genuine hairpin. Its connected
        // source cursor, rather than a positive dot between successive
        // chords, establishes forward progress.
        driverCommandAppend(command,position,&point.road,road->lane,0,nullptr);
    }
    command->roadFlags=(road->recovery.recoveryPose->flags>>16)&63u;
    driver->planningTarget=nullptr;return CAR_DRIVER_OK;
}
static int sourceTrafficBuildTarget(const DriverAIGoal* goal,DriverCommand* command,
    const DriverAIRoadState* road,DriverAIPerception* perception,DriverAIBase* driver)
{
    const auto points=sourceTrafficCommandPoints(driver,driverLaneSelectorForIndex(road->lane));
    const auto* neighbor=driverPerceptionFind(perception,goal->target);
    if(!neighbor){driver->result=CAR_DRIVER_INVALID_BINDING;return 0;}
    const float* target=goal->target->bindings.state->position;
    int nearest=-1;float fraction=0;double best=std::numeric_limits<double>::infinity();
    for(int i=1;i<points.count;++i) {
        const auto* a=points.points[i-1].sample.rawCenter;const auto* b=points.points[i].sample.rawCenter;
        double length=0,projection=0;
        for(int axis=0;axis<3;++axis){const double d=double(b[axis])-a[axis];length+=d*d;projection+=(double(target[axis])-a[axis])*d;}
        if(!(length>0))continue;
        const float t=static_cast<float>(std::clamp(projection/length,0.0,1.0));double distance=0;
        for(int axis=0;axis<3;++axis){const double d=double(target[axis])-(a[axis]+t*(b[axis]-a[axis]));distance+=d*d;}
        if(distance<best){best=distance;nearest=i;fraction=t;}
    }
    if(nearest<0){(void)sourceTrafficBuildRoad(command,road,driver);return 0;}
    const auto& a=points.points[nearest-1];const auto& b=points.points[nearest];
    const float dx=b.sample.rawCenter[0]-a.sample.rawCenter[0],dy=b.sample.rawCenter[1]-a.sample.rawCenter[1];
    const float length=std::hypot(dx,dy);if(!(length>0)){(void)sourceTrafficBuildRoad(command,road,driver);return 0;}
    float right[2]{a.right[0]+fraction*(b.right[0]-a.right[0]),a.right[1]+fraction*(b.right[1]-a.right[1])};
    const float acrossLength=std::hypot(right[0],right[1]);if(!(acrossLength>0)){(void)sourceTrafficBuildRoad(command,road,driver);return 0;}
    for(float& value:right)value/=acrossLength;
    float center[3],edges[2][3];
    for(int axis=0;axis<3;++axis) {
        center[axis]=a.sample.rawCenter[axis]+fraction*(b.sample.rawCenter[axis]-a.sample.rawCenter[axis]);
        edges[0][axis]=a.sample.boundary12[axis]+fraction*(b.sample.boundary12[axis]-a.sample.boundary12[axis]);
        edges[1][axis]=a.sample.boundary15[axis]+fraction*(b.sample.boundary15[axis]-a.sample.boundary15[axis]);
    }
    DriverLanePoints native{};
    for(int i=0;i<points.count;++i)native.points[native.count++]={points.points[i].road,road->lane,0,0};
    float margin=driverLanePassingMargin(driver,perception,neighbor,&native,nearest);if(goal->parameter)margin+=4;
    float sign=goal->kind==5?-1.0f:1.0f;
    if(perception->movement->bindings.owner->driverInfo->driverClass==3 && driver->environment->tuning->predictionWideBounds)sign=-sign;
    const float side=(target[0]-center[0])*right[0]+(target[1]-center[1])*right[1];
    const float first=(edges[0][0]-center[0])*right[0]+(edges[0][1]-center[1])*right[1];
    const float second=(edges[1][0]-center[0])*right[0]+(edges[1][1]-center[1])*right[1];
    const float lower=std::min(first,second)+perception->lateralExtent+1,upper=std::max(first,second)-perception->lateralExtent-1;
    const float across=minimumFinite(upper,maximumFinite(side+sign*(perception->lateralExtent+neighbor->effectiveHalfExtents[0]+margin),lower));
    float anchor[4]{center[0]+right[0]*across,center[1]+right[1]*across,center[2],1};
    const int start=sourceTrafficContinuation(points,command);
    for(int i=start;i<=nearest-2 && command->count<DRIVER_COMMAND_CAPACITY-1;++i)
        driverCommandAppend(command,points.points[i].position,&points.points[i].road,road->lane,0,nullptr);
    const int before=command->count;
    driverCommandAppend(command,anchor,&b.road,road->lane,1,nullptr);
    if(command->count==before){(void)sourceTrafficBuildRoad(command,road,driver);return 0;}
    command->lastSpeedPoint=command->count-1;
    (void)sourceTrafficBuildRoad(command,road,driver);return 1;
}
}
static void driverLaneAppendTransitionRange(const DriverLanePoints* points,DriverCommand* command,
    const DriverAIPerception* perception,int32_t last,int32_t keepInside,
    float initialLateral,float finalLateral)
{
    if(!points || !command || !perception || last<0 ||
        points->count>DRIVER_COMMAND_CAPACITY || last>=points->count) return;
    // Every authored point and lane must be live before writing any of the
    // resulting driver command. An incomplete command can lead AI through
    // scenery after the track owner was changed during Replay/menu teardown.
    for(int32_t i=0;i<=last;++i) {
        const DriverLanePoint& point=points->points[i];
        if (carRecoveryOwnedPoseIndex(point.road.group,point.road.pose)<0 ||
            point.lane<0 || point.lane>=21) return;
    }
    const DriverLanePoint* first=&points->points[0];
    const DriverLanePoint* finish=&points->points[last];
    float start[2],end[2];
    carRoadPreviewPointXY(first->road.pose,start,0.0f,authoredLateral(first));
    carRoadPreviewPointXY(finish->road.pose,end,0.0f,authoredLateral(finish));
    const float slope=finiteRatio(finalLateral-initialLateral,distanceXY(start,end));
    for(int32_t index=0;index<=last&&command->count<DRIVER_COMMAND_CAPACITY;++index){
        const DriverLanePoint* point=&points->points[index];
        const CarRecoveryPose* pose=point->road.pose;
        const float authored=authoredLateral(point);
        float center[2];
        carRoadPreviewPointXY(pose,center,0.0f,authored);
        const float change=distanceXY(start,center)*slope;
        float lateral=initialLateral+change;
        if(initialLateral<finalLateral){
            if(finalLateral<lateral)lateral=finalLateral;
        }else if(finalLateral<=initialLateral&&lateral<finalLateral)lateral=finalLateral;
        const float across=(lateral+authored)+point->lateralDelta;
        float lower,upper;
        if(keepInside){
            lower=(1.0f-pose->halfWidths[0])+perception->lateralExtent;
            upper=(pose->halfWidths[1]-1.0f)-perception->lateralExtent;
        }else{
            lower=-pose->halfWidths[0];upper=pose->halfWidths[1];
        }
        const float bounded=minimumFinite(upper,maximumFinite(across,lower));
        float position[4];driverRoadPointPosition(pose,position,0.0f,bounded);
        driverCommandAppend(command,position,&point->road,point->lane,1,NULL);
    }
}
void driverLaneAppendTransition(const DriverLanePoints* points,DriverCommand* command,
    const DriverAIPerception* perception,int32_t targetIndex,int32_t keepInside,
    float initialLateral,float finalLateral)
{
    if(targetIndex<3)return;
    driverLaneAppendTransitionRange(points,command,perception,targetIndex-2,keepInside,initialLateral,finalLateral);
}
CarDriverResult driverLaneContinueTargetCommand(const DriverAIGoal* goal,DriverCommand* command,
    DriverAIPerception* perception,const DriverLanePoints* points,float acrossOffset)
{
    CarMovement* target=goal->target;
    const VehicleState* targetState=target->bindings.state;
    const VehicleState* state=perception->movement->bindings.state;
    if(!(5.0f<targetState->speed)||!(5.0f<state->speed)||targetState->activeContactCount<3)
        return CAR_DRIVER_OK;
    float ownDirection[2],targetDirection[2];
    vectorNormalize2(ownDirection,state->velocity);
    vectorNormalize2(targetDirection,targetState->velocity);
    const float x=ownDirection[0]*targetDirection[0];
    const float y=ownDirection[1]*targetDirection[1];
    if(!(0.707099974155426f<x+y))return CAR_DRIVER_OK;
    CarDriver* controller=(CarDriver*)target->bindings.owner->controller;
    DriverCommand* targetCommand=carDriverMutableCommand(controller);
    if(!targetCommand)return CAR_DRIVER_INVALID_BINDING;
    const int32_t now=target->bindings.environment->clock->worldTimer;
    int32_t index=driverCommandClosestPoint(targetCommand,targetState,now);
    int32_t nearest=0;
    CarRecoverySelection road;
    while(command->count<DRIVER_COMMAND_CAPACITY&&driverCommandRoadAt(targetCommand,index,&road)){
        const CarRecoveryPose* pose=road.pose;
        const float* position=targetCommand->points[index].position;
        const float dx=position[0]-pose->position[0];
        const float dy=position[1]-pose->position[1];
        const float first=dx*pose->direction[1];
        const float second=dy*pose->direction[0];
        float across=(first-second)+acrossOffset;
        float lower=-999999.0f,upper=999999.0f;
        if(road.group->category!=1){
            lower=-pose->halfWidths[0];upper=pose->halfWidths[1];
        }else{
            nearest=driverLaneNearestFollowingPointOwned(points,position,nearest,
                (perception->movement->bindings.route->sourceRoadFlags&2u)!=0);
            if(nearest!=-1){
                const CarRecoveryPose* ownPose=points->points[nearest].road.pose;
                float left[2],right[2];
                carRoadPreviewPointXY(ownPose,left,0.0f,-ownPose->halfWidths[0]);
                carRoadPreviewPointXY(ownPose,right,0.0f,ownPose->halfWidths[1]);
                const float leftX=(left[0]-pose->position[0])*pose->direction[1];
                const float leftY=(left[1]-pose->position[1])*pose->direction[0];
                const float rightX=(right[0]-pose->position[0])*pose->direction[1];
                const float rightY=(right[1]-pose->position[1])*pose->direction[0];
                const float firstSide=leftX-leftY;
                const float secondSide=rightX-rightY;
                if(firstSide<secondSide){lower=firstSide;upper=secondSide;}
                else{lower=secondSide;upper=firstSide;}
            }
        }
        const float margin=perception->lateralExtent+1.0f;
        lower=lower+margin;upper=upper-margin;
        across=minimumFinite(upper,maximumFinite(across,lower));
        float next[4];driverRoadPointPosition(pose,next,0.0f,across);
        driverCommandAppend(command,next,&road,targetCommand->points[index].laneIndex,1,state);
        ++index;
    }
    return CAR_DRIVER_OK;
}
int32_t driverLaneBuildTargetPath(const DriverAIGoal* goal,DriverCommand* command,
    const DriverAIRoadState* road,DriverAIPerception* perception,DriverAIBase* driver)
{
    if(driver->kind==CAR_DRIVER_TRAFFIC && trafficDriverSourceNavigation58(driver->owner.traffic))
        return sourceTrafficBuildTarget(goal,command,road,perception,driver);
    DriverAINeighbor* neighbor=driverPerceptionFind(perception,goal->target);
    if(!neighbor){driver->result=CAR_DRIVER_INVALID_BINDING;return 0;}
    DriverLanePoints points;
    float initialLateral=0.0f;
    CarDriverResult result=driverLaneBuildPoints(&points,command,road,perception,driver,&initialLateral);
    if(result!=CAR_DRIVER_OK){driver->result=result;return 0;}
    const bool finiteSource=driverLanePreparedSourceContext(driver);
    int32_t nearest=-1;
    if(points.count)nearest=driverLaneNearestFollowingPointOwned(&points,goal->target->bindings.state->position,0,
        (driver->physics.movement->bindings.route->sourceRoadFlags&2u)!=0);
    CarRecoveryPose finitePose{};float finiteAuthored=0;
    if(finiteSource) {
        // PC sample_target interpolates the finite selected path before
        // applying the passing offset. A following sample's OUTGOING
        // tangent cannot project a target still on its incoming segment.
        double closest=std::numeric_limits<double>::infinity();
        const float* target=goal->target->bindings.state->position;
        for(int i=1;i<points.count;++i) {
            const auto* a=points.points[i-1].road.pose;
            const auto* b=points.points[i].road.pose;
            double length=0,projection=0;
            for(int axis=0;axis<3;++axis) {
                const double delta=double(b->position[axis])-a->position[axis];
                length+=delta*delta;projection+=(double(target[axis])-a->position[axis])*delta;
            }
            if(!(length>0))continue;
            const float t=static_cast<float>(std::clamp(projection/length,0.0,1.0));
            double distance=0;
            for(int axis=0;axis<3;++axis) {
                const double delta=double(target[axis])-(a->position[axis]+t*(b->position[axis]-a->position[axis]));
                distance+=delta*delta;
            }
            if(!(distance<closest))continue;
            closest=distance;nearest=i;finitePose=*b;
            for(int axis=0;axis<3;++axis)
                finitePose.position[axis]=a->position[axis]+t*(b->position[axis]-a->position[axis]);
            for(int axis=0;axis<2;++axis) {
                finitePose.direction[axis]=a->direction[axis]+t*(b->direction[axis]-a->direction[axis]);
                finitePose.halfWidths[axis]=a->halfWidths[axis]+t*(b->halfWidths[axis]-a->halfWidths[axis]);
            }
            const float norm=std::hypot(finitePose.direction[0],finitePose.direction[1]);
            if(norm>0)for(float& value:finitePose.direction)value/=norm;
            finiteAuthored=authoredLateral(&points.points[i-1])+t*(authoredLateral(&points.points[i])-authoredLateral(&points.points[i-1]));
        }
        if(!std::isfinite(closest))nearest=-1;
    }
    if(nearest!=-1){
        float passing=driverLanePassingMargin(driver,perception,neighbor,&points,nearest);
        if(goal->parameter)passing=passing+4.0f;
        const DriverLanePoint* point=&points.points[nearest];
        const CarRecoveryPose* pose=finiteSource?&finitePose:point->road.pose;
        const float* targetPosition=goal->target->bindings.state->position;
        const float dx=targetPosition[0]-pose->position[0];
        const float dy=targetPosition[1]-pose->position[1];
        const float firstSide=dx*pose->direction[1];
        const float secondSide=dy*pose->direction[0];
        const float side=firstSide-secondSide;
        if(driverLaneOutsideRoad(pose,side)<5.0f){
            /* The original optional call here only counts down through NOPs. */
            float sign=goal->kind==5?-1.0f:1.0f;
            const int32_t ownClass=perception->movement->bindings.owner->driverInfo->driverClass;
            if(ownClass==3&&driver->environment->tuning->predictionWideBounds)sign=-sign;
            const float firstWidth=perception->lateralExtent+neighbor->effectiveHalfExtents[0];
            const float totalWidth=firstWidth+passing;
            const float offset=sign*totalWidth;
            float across=(side+offset)+point->lateralDelta;
            const float lower=perception->lateralExtent-(pose->halfWidths[0]-1.0f);
            const float upper=(pose->halfWidths[1]-1.0f)-perception->lateralExtent;
            across=minimumFinite(upper,maximumFinite(across,lower));
            const float finalLateral=across-(finiteSource?finiteAuthored:authoredLateral(point));
            const float alongX=dx*pose->direction[0];
            const float alongY=dy*pose->direction[1];
            float position[4];driverRoadPointPosition(pose,position,finiteSource?0.0f:alongX+alongY,across);
            const bool sourceRacerContext=driverLaneSourceOrderedContext(driver);
            if(finiteSource) {
                // Native optional/mandatory decision records can share one
                // source knot. Reserve two actual geometric intervals for
                // the passing endpoint, rather than counting those aliases.
                int last=nearest,distinct=0;
                while(last>0 && distinct<2) {
                    const auto* previous=points.points[last-1].road.pose;
                    const auto* current=points.points[last].road.pose;
                    distinct+=!std::equal(previous->position,previous->position+3,current->position);
                    --last;
                }
                if(last>=0 && distinct==2)
                    driverLaneAppendTransitionRange(&points,command,perception,last,1,initialLateral,finalLateral);
            } else if(sourceRacerContext && command->count==0 && nearest>0 && nearest<3) {
                // A nearby target may belong to the first following PC
                // sample. Retain the preceding source samples already
                // selected above; otherwise the short native transition
                // emits none and Belt extrapolates the next corner tangent.
                driverLaneAppendTransitionRange(&points,command,perception,nearest-1,1,initialLateral,finalLateral);
            } else driverLaneAppendTransition(&points,command,perception,nearest,1,initialLateral,finalLateral);
            driverCommandAppend(command,position,&point->road,point->lane,1,NULL);
            command->lastSpeedPoint=command->count-1;
            const CarMovement* target=goal->target;
            const int32_t targetClass=target->bindings.owner->driverInfo->driverClass;
            const int32_t continuePath=target->bindings.player||(targetClass==3&&ownClass!=3);
            if(continuePath&&targetClass!=4){
                result=driverLaneContinueTargetCommand(goal,command,perception,&points,offset);
                if(result!=CAR_DRIVER_OK){driver->result=result;return 0;}
            }
            result=driverLaneBuildRoad(command,road,perception,1,1,driver);
            if(result!=CAR_DRIVER_OK){driver->result=result;return 0;}
            return 1;
        }
    }
    result=driverLaneBuildRoad(command,road,perception,1,1,driver);
    if(result!=CAR_DRIVER_OK)driver->result=result;
    return 0;
}
#include "indep/inc/TrafficDriver.hpp"
static float driverLaneDecisionAuthoredLateral(const CarRecoveryPose* pose,int32_t lane)
{
    return (float)((int32_t)pose->laneOffsetsQuantized[lane]*256)*0.0000152587890625f;
}
static float lateralPosition(const CarRecoveryPose* pose,const float position[2])
{
    const float x=(position[0]-pose->position[0])*pose->direction[1];
    const float y=(position[1]-pose->position[1])*pose->direction[0];
    return x-y;
}
int32_t driverLaneTargetHasRoom(const DriverAIGoal* goal,const DriverAINeighbor* neighbor,
    const DriverAIPerception* perception)
{
    if(driverAIGoalUsesRoad(goal->kind))return 1;
    if(!driverAIGoalUsesTarget(goal->kind))return 0;
    const CarDriver* target=(const CarDriver*)goal->target->bindings.owner->controller;
    if(!(carDriverLateralExcess(target)<-0.0010000000474974513f))return 1;
    const CarRecoveryPose* pose=carDriverCurrentPose(target,1);
    const float across=lateralPosition(pose,goal->target->bindings.state->position);
    const float width=neighbor->effectiveHalfExtents[0]+perception->lateralExtent;
    const float clearance=width+5.0f;
    if(goal->kind==5)return -pose->halfWidths[0]<across-clearance;
    return across+clearance<pose->halfWidths[1];
}
int32_t driverLanePreferredPassingSide(const DriverAINeighbor* neighbor,
    const DriverAIPerception* perception,const DriverAIRoadState* road)
{
    const float curvature=driverLaneRoadCurvature(road);
    const CarRecoveryPose* first=road->recovery.recoveryPose;
    const VehicleState* other=neighbor->movement->bindings.state;
    const CarRecoveryPose* following=carRecoveryFirstFollowingPose(road->group,other->position,first);
    if(!following)following=first;
    const float raw=lateralPosition(following,other->position);
    const float own=lateralPosition(first,perception->movement->bindings.state->position)-driverLaneDecisionAuthoredLateral(first,road->lane);
    const float target=raw-driverLaneDecisionAuthoredLateral(following,road->lane);
    int32_t selected=1,forced=0;
    if(perception->movement->bindings.owner->driverInfo->driverClass==3&&target<5.0f){selected=0;forced=1;}
    if(!forced&&fabsf(own)<=1.0f&&fabsf(target)<=1.0f&&50.0f<neighbor->localPosition[1]&&
       0.11999999731779099f<=fabsf(curvature)){
        selected=0.0f<curvature?0:1;forced=1;
    }
    if(!forced)selected=target<own?0:1;
    const float width=neighbor->effectiveHalfExtents[0]+perception->lateralExtent;
    const float clearance=width+5.0f;
    const int32_t fits=selected?!(raw-clearance < -following->halfWidths[0]):
        !(following->halfWidths[1]<raw+clearance);
    return fits?selected:selected^1;
}
CarDriverResult driverLanePublishTarget(const DriverAIGoal* goal,DriverAIBase* driver,
    int32_t enabled,DriverAIPerception* perception)
{
    if(driverAIGoalUsesRoad(goal->kind)){
        driver->planningTarget=NULL;return CAR_DRIVER_OK;
    }
    if(!driverAIGoalUsesTarget(goal->kind))return CAR_DRIVER_OK;
    if(!enabled){driver->planningTarget=NULL;return CAR_DRIVER_OK;}
    CarMovement* target=goal->target;
    int32_t allowed=1;
    if(target->bindings.owner->driverInfo->driverClass==3){
        const float x=target->bindings.state->orientation[0]*perception->movement->bindings.state->orientation[0];
        const float y=target->bindings.state->orientation[1]*perception->movement->bindings.state->orientation[1];
        if(x+y<0.0f){
            const CarDriver* controller=(const CarDriver*)target->bindings.owner->controller;
            const DriverAIBase* other=NULL;
            if(controller->kind==CAR_DRIVER_AI&&controller->owner.ai)other=&controller->owner.ai->base;
            if(controller->kind==CAR_DRIVER_TRAFFIC&&controller->owner.traffic)other=&controller->owner.traffic->base;
            if(!other||!other->currentGoal)return CAR_DRIVER_INVALID_BINDING;
            const DriverAIGoal* current=other->currentGoal;
            const int32_t action=other->action?driverAIActionKind(other->action):11;
            if(driverAIGoalUsesTarget(current->kind)&&current->target==perception->movement){
                if((current->kind==5&&goal->kind==6)||(current->kind==6&&goal->kind==5))allowed=0;
            }
            if(action==6&&goal->kind==5)allowed=0;
        }
    }
    if(allowed){
        DriverAINeighbor* neighbor=driverPerceptionFind(perception,target);
        if(!neighbor)return CAR_DRIVER_INVALID_BINDING;
        if(driverLaneTargetHasRoom(goal,neighbor,perception))driver->planningTarget=target;
    }
    return CAR_DRIVER_OK;
}
void driverLaneAppendCommandPoint(DriverCommand* command,const DriverLanePoint* point,float lateral)
{
    float position[4];
    const float across=lateral+driverLaneGeometryAuthoredLateral(point->road.pose,point->lane);
    driverRoadPointPosition(point->road.pose,position,0.0f,across);
    driverCommandAppend(command,position,&point->road,point->lane,1,NULL);
}
int32_t driverLanePlanGoal(const DriverAIGoal* goal,DriverCommand* command,
    const DriverAIRoadState* road,DriverAIPerception* perception,DriverAIBase* driver,int32_t mode)
{
    const CarMovement* movement=perception->movement;
    const CarDriver* controller=(const CarDriver*)movement->bindings.owner->controller;
    const DriverCommand* input=carDriverCommand(controller);
    if(!input){driver->result=CAR_DRIVER_INVALID_BINDING;return 0;}
    const int32_t now=movement->bindings.environment->clock->worldTimer;
    driverCommandCopy(command,input);
    driverCommandAdvance(command,movement->bindings.state,now,0.0f);
    const int32_t allowed=driverLaneGoalAllowed(goal,road,perception,driver->physics.routeVehicleClass);
    int32_t accepted=0;
    CarDriverResult result=CAR_DRIVER_OK;
    if(allowed){
        if(driverAIGoalUsesRoad(goal->kind)){
            DriverAIRoadState selected=*road;
            const int32_t lane=driverAILaneForClass(goal->kind,driver->physics.routeVehicleClass);
            driverAIRoadSetLane(&selected,lane,0,now);
            result=driverLaneBuildRoad(command,&selected,perception,mode,1,driver);
            accepted=1;
        }else accepted=driverLaneBuildTargetPath(goal,command,road,perception,driver);
    }else result=driverLaneBuildRoad(command,road,perception,mode,1,driver);
    if(result!=CAR_DRIVER_OK){driver->result=result;return 0;}
    /* This caller disables target publication; an unrelated goal kind does
     * not overwrite the current target. */
    result=driverLanePublishTarget(goal,driver,0,perception);
    if(result!=CAR_DRIVER_OK){driver->result=result;return 0;}
    return accepted;
}
int32_t driverLaneEvaluateGoal(const DriverAIGoal* goal,DriverCommand* command,
    const DriverAIRoadState* road,DriverAIPerception* perception,DriverAIBase* driver,
    int32_t mode,int32_t followTarget,float horizon,float* speed,CarMovement** collision,float* time)
{
    *speed=-1.0f;
    *collision=NULL;
    *time=99999.0f;
    if(!driverLanePlanGoal(goal,command,road,perception,driver,mode))return 0;
    *speed=driverCommandPlanSpeed(command,&driver->physics);
    if(!(-1.0f<*speed))return 0;
    if(followTarget){
        *speed=*speed*1.2000000476837158f;
        driver->planningTarget=goal->target;
    }else driver->planningTarget=NULL;
    *collision=driverCollisionPredictNeighbors(driver,command,perception,road,horizon,time,
        driver->environment->simulation->world);
    return horizon<*time;
}
#include "indep/inc/Race.hpp"
static float driverLanePlanAuthoredLateral(const CarRecoveryPose* pose,int32_t lane)
{
    return (float)((int32_t)pose->laneOffsetsQuantized[lane]*256)*0.0000152587890625f;
}
float driverLaneLateralStep(const DriverAIBase* driver,const DriverAIRoadState* road,int32_t mode)
{
    if(mode==1)return 0.0f;
    if(mode==2||mode==3||driver->physics.movement->bindings.ownerMotion->inputCategory==CAR_DRIVER_TRAFFIC)
        return 0.5f;
    const WorldSimulation* simulation=driver->environment->simulation;
    if(raceFrameConnectionWindowActive(simulation->race,driver->physics.movement->bindings.owner,
        &raceConnectionDefaultTiming))return 0.0f;
    const float speed=driver->physics.movement->bindings.state->speed;
    if(speed<=driver->environment->tuning->lateralStepSpeed)return 0.0f;
    if(speed<=driver->environment->tuning->lateralStepFastSpeed)return 0.25f;
    const int32_t now=driver->physics.movement->bindings.environment->clock->worldTimer;
    return driverAIRoadSelectionLocked(road,now)?0.25f:0.5f;
}
int32_t driverLaneAdvancePoint(DriverAIBase* driver,CarRecoverySelection* road,int32_t* lane,
    float* lateralDelta,int32_t* changedConnection)
{
    // The command can outlive a route selection during Replay or a road
    // branch transition. Its point must still belong to this exact group.
    if (!driver || !road || !lane || !lateralDelta || !changedConnection ||
        *lane<0 || *lane>=21 ||
        carRecoveryOwnedPoseIndex(road->group,road->pose)<0) {
        if (driver) driver->result=CAR_DRIVER_MISSING_ROAD;
        return 0;
    }
    const CarRecoveryPointRegistry* registry=driver->physics.movement->bindings.recoveryPoints;
    const CarRecoveryPose* current=road->pose;
    if((current->flags&255u)!=255u){
        const CarRecoveryConnection* connection=carRecoveryPointConnection(registry,current);
        if(!connection){driver->result=CAR_DRIVER_MISSING_ROAD;return 0;}
        const float previousLateral=driverLanePlanAuthoredLateral(current,*lane);
        if(driverAISelectConnection(driver,connection,lane,driver->currentRoad)){
            connection=driverAIResolveImportedConnection(driver,road->group,connection,lane);
            float point[4];
            driverRoadPointPosition(current,point,0.0f,previousLateral);
            road->group=carRecoveryConnectionGroup(registry,connection);
            road->pose=carRecoveryConnectionPose(registry,connection);
            if(!road->group||!road->pose){driver->result=CAR_DRIVER_MISSING_ROAD;return 0;}
            const float x=point[0]-road->pose->position[0];
            const float y=point[1]-road->pose->position[1];
            const float first=x*road->pose->direction[1];
            const float second=y*road->pose->direction[0];
            *lateralDelta=(first-second)-driverLanePlanAuthoredLateral(road->pose,*lane);
            *changedConnection=1;
            return 1;
        }
        if(driver->result!=CAR_DRIVER_OK)return 0;
    }
    const int32_t next=carRecoveryOwnedPoseIndex(road->group,current)+1;
    if(next>=road->group->poseCount)return 0;
    road->pose=&road->group->poses[next];
    *lateralDelta=0.0f;
    *changedConnection=0;
    return 1;
}
struct ImportedTrafficLanePoints { int32_t count{}; std::vector<DriverLanePoint> points; };
static void appendLanePoint(ImportedTrafficLanePoints* points,const CarRecoverySelection* road,
    int32_t lane,float delta,int32_t changed)
{ points->points.push_back({*road,lane,delta,changed});++points->count; }
static void appendLanePoint(DriverLanePoints* points,const CarRecoverySelection* road,
    int32_t lane,float lateralDelta,int32_t changedConnection)
{
    DriverLanePoint* point=&points->points[points->count++];
    point->road=*road;
    point->lane=lane;
    point->lateralDelta=lateralDelta;
    point->changedConnection=changedConnection;
}
// Native Catmull-Rom needs the source samples bracketing the vehicle's
// segment. PC AIP samples can be100m apart: starting at only the first
// following sample extrapolates the NEXT tangent backwards across a corner.
// Retain up to two distinct preceding samples, without synthesizing points,
// making another branch decision or changing the twenty-point command limit.
template<class Points>
static void driverLaneSourcePredecessors(Points* output,const CarRecoverySelection& cursor,
    int32_t lane,DriverAIBase* driver,float* initialDelta,int32_t* initialChanged)
{
    DriverLanePoint context[3]{};int count=0,distinct=0;bool usedHistory=false;
    CarRecoverySelection at=cursor;
    const auto* registry=driver->physics.movement->bindings.recoveryPoints;
    const auto same=[](const CarRecoveryPose* a,const CarRecoveryPose* b) {
        return std::equal(a->position,a->position+3,b->position);
    };
    while(count<3 && distinct<2) {
        CarRecoverySelection prior{};bool crossed=false;
        const int index=carRecoveryOwnedPoseIndex(at.group,at.pose);
        if(index>0)prior={at.group,&at.group->poses[index-1]};
        else if(index==0 && !usedHistory && driver->previousGroupId>=0 && driver->previousGroupId!=at.group->id) {
            const CarRecoveryGroup* previous=nullptr;
            for(size_t g=0;g<registry->groupCount;++g)if(registry->groups[g].id==driver->previousGroupId)previous=&registry->groups[g];
            // A refresh can also change previousGroupId. Only borrow this
            // owner when the retained actual command traversed that branch.
            bool planned=false;const auto& retained=driver->controls->command;
            for(int point=0;point+1<retained.count;++point)
                if(retained.points[point].road.group==previous && retained.points[point+1].road.group==at.group)planned=true;
            if(!previous || !planned)break;
            for(int point=previous->poseCount-1;point>=0;--point) {
                const auto* candidate=&previous->poses[point];
                if((candidate->flags&255u)==255u)continue;
                const auto* connection=carRecoveryPointConnection(registry,candidate);
                if(connection && !(connection->flags&8u) && carRecoveryConnectionGroup(registry,connection)==at.group &&
                    carRecoveryConnectionPose(registry,connection)==at.pose) {
                    prior={previous,candidate};crossed=true;break;
                }
            }
            if(!prior.pose)break;
            usedHistory=true;
        } else break;
        if(same(prior.pose,at.pose) && !crossed){at=prior;continue;}
        if(crossed) {
            float position[4];driverRoadPointPosition(prior.pose,position,0,driverLanePlanAuthoredLateral(prior.pose,lane));
            const float dx=position[0]-at.pose->position[0],dy=position[1]-at.pose->position[1];
            const float transfer=dx*at.pose->direction[1]-dy*at.pose->direction[0]-driverLanePlanAuthoredLateral(at.pose,lane);
            // Keep the source junction's two bases for the existing exact
            // coalescing step. No source marker or speed point is discarded.
            if(count){context[count-1].changedConnection=1;context[count-1].lateralDelta=transfer;}
            else {*initialChanged=1;*initialDelta=transfer;}
        }
        context[count++]={prior,lane,0,0};
        distinct+=!same(prior.pose,at.pose);at=prior;
    }
    for(int point=count-1;point>=0;--point)
        appendLanePoint(output,&context[point].road,context[point].lane,context[point].lateralDelta,context[point].changedConnection);
}

template<class Points>
static bool driverLaneSourceLateral(const Points& points,const float position[3],float* lateral)
{
    double nearest=std::numeric_limits<double>::infinity();bool found=false;
    for(int32_t index=1;index<points.count;++index){
        const auto& first=points.points[index-1];const auto& last=points.points[index];
        float a[4],b[4];
        driverRoadPointPosition(first.road.pose,a,0,driverLanePlanAuthoredLateral(first.road.pose,first.lane));
        driverRoadPointPosition(last.road.pose,b,0,driverLanePlanAuthoredLateral(last.road.pose,last.lane));
        const double dx=static_cast<double>(b[0])-a[0],dy=static_cast<double>(b[1])-a[1];
        const double dz=static_cast<double>(b[2])-a[2],planar=dx*dx+dy*dy;
        if(!(planar>0))continue;
        const double px=static_cast<double>(position[0])-a[0],py=static_cast<double>(position[1])-a[1];
        const double pz=static_cast<double>(position[2])-a[2];
        const double fraction=std::clamp((px*dx+py*dy+pz*dz)/(planar+dz*dz),0.0,1.0);
        const double ex=px-fraction*dx,ey=py-fraction*dy,ez=pz-fraction*dz;
        const double squared=ex*ex+ey*ey+ez*ez;
        if(squared<nearest){nearest=squared;found=true;*lateral=static_cast<float>((px*dy-py*dx)/std::sqrt(planar));}
    }
    return found;
}

template<class Points>
static CarDriverResult driverLaneBuildPointsOwned(Points* points,const DriverCommand* command,
    const DriverAIRoadState* road,const DriverAIPerception* perception,DriverAIBase* driver,float* lateral,int32_t capacity)
{
    points->count=0;
    CarRecoverySelection cursor={road->group,road->recovery.recoveryPose};
    int32_t lane=road->lane,changed=0;
    float lateralDelta=0.0f;
    if(command->count>0){
        const DriverCommandPoint* last=&command->points[command->count-1];
        cursor.group=last->road.group;
        if(perception->movement->bindings.owner->driverInfo->driverClass==2&&cursor.group&&cursor.group->category==1)
            cursor.group=road->group;
        else{
            cursor.pose=last->road.pose;
            lane=last->laneIndex;
        }
        if(!cursor.group||!cursor.pose)return CAR_DRIVER_MISSING_ROAD;
        for(;;){
            if(!driverLaneAdvancePoint(driver,&cursor,&lane,&lateralDelta,&changed))return driver->result;
            const float x=last->position[0]-cursor.pose->position[0];
            const float y=last->position[1]-cursor.pose->position[1];
            const float first=x*cursor.pose->direction[0];
            const float second=y*cursor.pose->direction[1];
            if(!(-10.0f<first+second))break;
        }
    }
    if(!cursor.pose)return CAR_DRIVER_OK;
    const float* position=perception->movement->bindings.state->position;
    const bool sourceRacerContext=command->count==0 && driverLaneSourceOrderedContext(driver);
    if(sourceRacerContext)driverLaneSourcePredecessors(points,cursor,lane,driver,&lateralDelta,&changed);
    if(command->count>0){
        const DriverCommandPoint* last=&command->points[command->count-1];
        CarRecoverySelection previous;
        const CarRecoveryPose* basis=driverCommandRoadAt(command,command->count-1,&previous)?previous.pose:cursor.pose;
        const float x=last->position[0]-basis->position[0];
        const float y=last->position[1]-basis->position[1];
        const float first=x*basis->direction[1];
        const float second=y*basis->direction[0];
        *lateral=first-second;
    }else if(!sourceRacerContext){
        const auto* basis=points->count?points->points[0].road.pose:cursor.pose;
        const float x=position[0]-basis->position[0];
        const float y=position[1]-basis->position[1];
        const float first=x*basis->direction[1];
        const float second=y*basis->direction[0];
        *lateral=first-second;
    }
    if(!sourceRacerContext)*lateral=*lateral-driverLanePlanAuthoredLateral(cursor.pose,road->lane);
    const bool sourceCorridor=(driver->physics.movement->bindings.route->sourceRoadFlags&2u)!=0;
    appendLanePoint(points,&cursor,lane,lateralDelta,sourceCorridor?changed:0);
    if(!driverLaneAdvancePoint(driver,&cursor,&lane,&lateralDelta,&changed))return driver->result;
    appendLanePoint(points,&cursor,lane,lateralDelta,sourceCorridor?changed:0);
    if(sourceRacerContext){
        // The retained predecessors are spline history. Neither their old
        // tangent nor a future bend's infinite tangent measures the car's
        // present lateral position on a sparse PC road. Use the finite
        // authored racing-line segments around the current source sample,
        // selecting by the same three-dimensional closest-segment metric
        // used by the imported polyline actuator.
        if(!driverLaneSourceLateral(*points,position,lateral))return driver->result=CAR_DRIVER_MISSING_ROAD;
    }
    const auto* route=driver->physics.movement->bindings.route;
    if(!sourceRacerContext && command->count==0 && driver->kind==CAR_DRIVER_AI && (route->sourceRoadFlags&2u) &&
        route->nativePreparedPaths && route->nativePreparedInputVersion>=53u) {
        // The native current pose is the following knot. Before a sparse
        // PC bend its outgoing tangent is not the car's incoming lane.
        // Measure the initial correction on the finite adjacent lane
        // segments, without inserting history or moving a decision owner.
        DriverLanePoints basis{};
        const auto* group=road->group;const auto* current=road->recovery.recoveryPose;
        const int32_t at=carRecoveryOwnedPoseIndex(group,current);
        if(at>=0) {
            const auto distinct=[&](const CarRecoveryPose& other) {
                return other.position[0]!=current->position[0] || other.position[1]!=current->position[1] ||
                    other.position[2]!=current->position[2];
            };
            int32_t before=at-1,after=at+1;
            while(before>=0 && !distinct(group->poses[before]))--before;
            while(after<group->poseCount && !distinct(group->poses[after]))++after;
            const auto append=[&](int32_t index) {
                const CarRecoverySelection selected{group,&group->poses[index]};
                appendLanePoint(&basis,&selected,road->lane,0,0);
            };
            if(before>=0)append(before);
            append(at);
            if(after<group->poseCount)append(after);
            if(basis.count>=2 && !driverLaneSourceLateral(basis,position,lateral))
                return driver->result=CAR_DRIVER_MISSING_ROAD;
        }
    }
    const float x=position[0]-cursor.pose->position[0];
    const float y=position[1]-cursor.pose->position[1];
    float distance=sqrtf(x*x+y*y);
    const float range=driverPlanningDistance(&driver->physics);
    while((distance<=range||points->count<5)&&points->count<capacity){
        distance=distance+cursor.pose->segmentLength;
        if(!driverLaneAdvancePoint(driver,&cursor,&lane,&lateralDelta,&changed))return driver->result;
        appendLanePoint(points,&cursor,lane,lateralDelta,changed);
    }
    return driver->result;
}
CarDriverResult driverLaneBuildPoints(DriverLanePoints* points,const DriverCommand* command,
    const DriverAIRoadState* road,const DriverAIPerception* perception,DriverAIBase* driver,float* lateral)
{ return driverLaneBuildPointsOwned(points,command,road,perception,driver,lateral,DRIVER_COMMAND_CAPACITY); }

// Imported roads contain collinear format-adapter poses. Preserve their
// individual lateral steps without spending the native command's twenty
// entries before reaching its original physical planning distance.
static bool driverLaneSameLinearCommand(const DriverLanePoint& first,float firstOffset,
    const DriverLanePoint& middle,float middleOffset,const DriverLanePoint& last,float lastOffset)
{
    if(first.road.group!=middle.road.group || middle.road.group!=last.road.group ||
       first.lane!=middle.lane || middle.lane!=last.lane || middle.changedConnection ||
       (middle.road.pose->flags&255u)!=255u ||
       (first.road.pose->flags&~255u)!=(middle.road.pose->flags&~255u) ||
       (middle.road.pose->flags&~255u)!=(last.road.pose->flags&~255u))return false;
    // These newly appended actuator points all have targetSpeed=0. The
    // traffic speed rule consumes the physical curve, not Road laneSpeeds.
    // Original source road samples/speeds remain in the recovery resource;
    // their quantized interpolation must not manufacture command milestones.
    float a[4],b[4],c[4];
    driverRoadPointPosition(first.road.pose,a,0,firstOffset+driverLaneGeometryAuthoredLateral(first.road.pose,first.lane));
    driverRoadPointPosition(middle.road.pose,b,0,middleOffset+driverLaneGeometryAuthoredLateral(middle.road.pose,middle.lane));
    driverRoadPointPosition(last.road.pose,c,0,lastOffset+driverLaneGeometryAuthoredLateral(last.road.pose,last.lane));
    double denominator=0,numerator=0;
    for(int axis=0;axis<3;++axis){const double d=static_cast<double>(c[axis])-a[axis];denominator+=d*d;numerator+=(static_cast<double>(b[axis])-a[axis])*d;}
    if(!(denominator>0 && numerator>0 && numerator<denominator))return false;
    const double t=numerator/denominator;
    for(int axis=0;axis<3;++axis){
        const float scale=maximumFinite(fabsf(a[axis]),maximumFinite(fabsf(b[axis]),fabsf(c[axis])));
        const float ulp=std::nextafter(scale,std::numeric_limits<float>::infinity())-scale;
        if(fabs(static_cast<double>(b[axis])-(a[axis]+t*(static_cast<double>(c[axis])-a[axis])))>4.0*ulp)return false;
    }
    return true;
}
CarDriverResult driverLaneBuildRoad(DriverCommand* command,const DriverAIRoadState* road,
    DriverAIPerception* perception,int32_t mode,int32_t keepInside,DriverAIBase* driver)
{
    if(!road||!command||!perception||driverAIRoadEmpty(road))
        return CAR_DRIVER_OK;
    if(driver->kind==CAR_DRIVER_TRAFFIC && trafficDriverSourceNavigation58(driver->owner.traffic))
        return sourceTrafficBuildRoad(command,road,driver,mode,keepInside,perception);
    command->roadFlags=(road->recovery.recoveryPose->flags>>16)&63u;
    if(command->count>=DRIVER_COMMAND_CAPACITY)return CAR_DRIVER_OK;
    DriverLanePoints points;
    ImportedTrafficLanePoints imported;
    float lateral=0.0f;
    const bool sourceCorridor=(driver->physics.movement->bindings.route->sourceRoadFlags&2u)!=0;
    const bool sourceTraffic=sourceCorridor && !driver->physics.movement->bindings.route->nativePreparedPaths &&
        road->group->category==1;
    int32_t count=0;CarDriverResult result;
    if(sourceTraffic){
        const auto* registry=driver->physics.movement->bindings.recoveryPoints;int32_t capacity=1;
        for(size_t gi=0;gi<registry->groupCount;++gi)if(registry->groups[gi].category==1)capacity+=registry->groups[gi].poseCount;
        imported.points.reserve(DRIVER_COMMAND_CAPACITY);
        result=driverLaneBuildPointsOwned(&imported,command,road,perception,driver,&lateral,capacity);count=imported.count;
    }else{result=driverLaneBuildPoints(&points,command,road,perception,driver,&lateral);count=points.count;}
    if(result!=CAR_DRIVER_OK)return result;
    const auto* pathPolicy=driver->physics.movement->bindings.route;
    if(driver->kind==CAR_DRIVER_AI && sourceCorridor && pathPolicy->nativePreparedPaths &&
       pathPolicy->nativePreparedInputVersion>=58u && command->count==0 && mode==0) {
        // PC normal navigation requests the selected authored line. Retaining
        // the body's collision/passing displacement in a fresh sparse command
        // makes that path itself cut a fence when the PAL lateral step is zero.
        // Physics owns the actual error; maneuver/yield commands keep theirs.
        lateral=0;
    }
    const auto pointAt=[&](int32_t index)->const DriverLanePoint&{return sourceTraffic?imported.points[index]:points.points[index];};
    float step=driverLaneLateralStep(driver,road,mode);
    float originalOffsets[DRIVER_COMMAND_CAPACITY];std::vector<float> importedOffsets(sourceTraffic?count:0);
    float* offsets=sourceTraffic?importedOffsets.data():originalOffsets;
    const bool sourceRacerHistory=command->count==0 && driverLaneSourceOrderedContext(driver);
    bool reachedCurrent=!sourceRacerHistory;
    for(int32_t index=0;index<count;++index){
        const DriverLanePoint* point=&pointAt(index);
        if(!reachedCurrent){
            reachedCurrent=point->road.group==road->group && point->road.pose==road->recovery.recoveryPose;
            if(!reachedCurrent){
                // Past samples shape the spline. Their old road bounds and
                // lane transitions must not update the present controller's
                // lateral state before its actual current source sample.
                offsets[index]=lateral;
                continue;
            }
        }
        if(mode==0&&point->changedConnection)step=minimumFinite(step,0.25f);
        // Imported source branches meet at one junction but may use different
        // tangents and racing lines. Transfer the previous lateral position
        // into the destination's basis before applying its exact corridor.
        // Applying that transfer after the bound moves the command outside
        // the selected road and can reject every otherwise valid fork lane.
        if(sourceCorridor)lateral+=point->lateralDelta;
        driverLaneAdjustLateral(&lateral,mode,point->road.pose,sourceCorridor?point->lane:road->lane,
            keepInside || sourceCorridor,step,perception->lateralExtent);
        if(!sourceCorridor)lateral+=point->lateralDelta;
        offsets[index]=lateral;
    }
    const int32_t disabled=driver->environment->simulation->collisions->carPolicy.secondaryCollisionDisabled;
    std::vector<int32_t> selected;
    if(sourceTraffic){selected.reserve(count);
        for(int32_t index=0;index<count;++index){
            if(disabled&&mode==0)offsets[index]=0.0f;
            while(selected.size()>=2 && driverLaneSameLinearCommand(pointAt(selected[selected.size()-2]),offsets[selected[selected.size()-2]],
                pointAt(selected.back()),offsets[selected.back()],pointAt(index),offsets[index]))selected.pop_back();
            selected.push_back(index);
        }
        // The original collector measures road-pose segments. Its lateral
        // correction adds physical distance to the actual actuator curve.
        // Retain the first point reaching the original planning distance;
        // later source samples are outside that command horizon.
        float previous[4];float covered=0;
        if(command->count){
            std::copy(command->points[command->count-1].position,command->points[command->count-1].position+4,previous);
            covered=command->length+driverCommandDistanceThree(command->points[0].position,perception->movement->bindings.state->position);
        }else std::copy(perception->movement->bindings.state->position,perception->movement->bindings.state->position+4,previous);
        const float range=driverPlanningDistance(&driver->physics);
        for(size_t output=0;output<selected.size();++output){
            const int32_t index=selected[output];const auto& point=pointAt(index);float position[4];
            driverRoadPointPosition(point.road.pose,position,0,offsets[index]+driverLaneGeometryAuthoredLateral(point.road.pose,point.lane));
            covered+=driverCommandDistanceThree(previous,position);
            std::copy(position,position+4,previous);
            if(covered>=range && output+static_cast<size_t>(command->count)>=1){selected.resize(output+1);break;}
        }
    }
    const int32_t outputCount=sourceTraffic?static_cast<int32_t>(selected.size()):count;
    hp2::Require(command->count>=0 && command->count<=DRIVER_COMMAND_CAPACITY,
        "Road command prefix exceeds its native twenty-point owner");
    for(int32_t output=0;output<outputCount;++output){
        const int32_t index=sourceTraffic?selected[output]:output;
        if(disabled&&mode==0)offsets[index]=0.0f;
        const auto& point=pointAt(index);
        const auto* previous=command->count>0?command->points[command->count-1].road.pose:nullptr;
        const auto* route=sourceCorridor?driver->physics.movement->bindings.route:nullptr;
        // The imported junction adapter may coalesce geometric samples,
        // but a published native passing/braking anchor belongs to its
        // target. Replacing it with the next road origin moves the obstacle
        // constraint past the obstacle. Older recordings retain that adapter.
        const bool retainedNativeAnchor=sourceCorridor && route->nativePreparedPaths &&
            route->nativePreparedInputVersion>=26u && command->lastSpeedPoint==command->count-1;
        if(sourceCorridor && previous && !retainedNativeAnchor && (point.changedConnection || (
            previous->position[0]==point.road.pose->position[0] &&
            previous->position[1]==point.road.pose->position[1] &&
            previous->position[2]==point.road.pose->position[2]))) {
            // AIP sections share the same junction sample. The optional and
            // mandatory native decision records also share that origin.
            // Publish one geometric command point in the destination basis.
            // Traffic half-edge targets can differ even when their source
            // junction centers coincide: each entered AIP frame supplies its
            // own tangent and width. The explicit connection owns that same
            // one-point transfer, not floating-point equality of its targets.
            // Emitting both projected lateral points creates a short backward
            // segment; the normal backtracking guard then rejects the entire
            // following curve even though the selected branch is valid.
            float position[4];
            driverRoadPointPosition(point.road.pose,position,0.0f,offsets[index]+
                driverLaneGeometryAuthoredLateral(point.road.pose,point.lane));
            const int32_t last=command->count-1;
            driverCommandSetPoint(command,last,position,&point.road,point.lane,command->points[last].targetSpeed);
        } else {
            // The command is a finite window over the unchanged Recovery
            // graph, not storage for every bend in the requested horizon.
            // Keep each published bend/marker verbatim. Its final road/pose
            // owner remains the continuation cursor for the next ordinary
            // planning pass; never replace excess bends with a long chord.
            if(sourceTraffic && command->count==DRIVER_COMMAND_CAPACITY)break;
            driverLaneAppendCommandPoint(command,&point,offsets[index]);
        }
    }
    /* This caller constructs a road goal (lane parity selects kind 1 or 2).
     * Its original goal-publication branch clears the same planner target. */
    driver->planningTarget=NULL;
    return CAR_DRIVER_OK;
}
static int32_t driverLaneNearestFollowingPointOwned(const DriverLanePoints* points,
    const float position[2],int32_t first,bool exactSourcePoints)
{
    float nearestDistance=100000000376832.0f;
    int32_t nearest=-1;
    for(int32_t index=first<0?0:first;index<points->count;){
        const CarRecoveryPose* pose=points->points[index].road.pose;
        const float x=pose->position[0]-position[0];
        const float y=pose->position[1]-position[1];
        const float distance=sqrtf(x*x+y*y);
        const float firstProjection=(position[0]-pose->position[0])*pose->direction[0];
        const float secondProjection=(position[1]-pose->position[1])*pose->direction[1];
        const float projection=-(firstProjection+secondProjection);
        if(0.0f<projection&&distance<nearestDistance){nearestDistance=distance;nearest=index;}
        // The native skip assumes road samples no farther apart than24m.
        // Imported PC samples can be100m apart. Their bounded twenty-point
        // list must be examined in full or the actual passing target may
        // be skipped, even though its owner is present in this command.
        const int32_t skip=exactSourcePoints?0:convertFloatToInt32(distance*0.0416666679084301f)-2;
        index=index+(0<skip?skip:0)+1;
    }
    return nearest;
}
int32_t driverLaneNearestFollowingPoint(const DriverLanePoints* points,const float position[2],int32_t first)
{
    return driverLaneNearestFollowingPointOwned(points,position,first,false);
}
float driverLanePassingMargin(const DriverAIBase* driver,const DriverAIPerception* perception,
    const DriverAINeighbor* neighbor,const DriverLanePoints* points,int32_t nearest)
{
    if(!neighbor)return 0.0f;
    float clearance=0.0f;
    if(points->count){
        if(nearest==-1)
            nearest=driverLaneNearestFollowingPointOwned(points,neighbor->movement->bindings.state->position,0,
                (driver->physics.movement->bindings.route->sourceRoadFlags&2u)!=0);
        if(nearest!=-1){
            const DriverLanePoint* first=&points->points[0];
            const DriverLanePoint* target=&points->points[nearest];
            const float* ownPosition=perception->movement->bindings.state->position;
            const float* targetPosition=neighbor->movement->bindings.state->position;
            const CarRecoveryPose* ownPose=first->road.pose;
            const CarRecoveryPose* targetPose=target->road.pose;
            const float ownX=(ownPosition[0]-ownPose->position[0])*ownPose->direction[1];
            const float ownY=(ownPosition[1]-ownPose->position[1])*ownPose->direction[0];
            const float targetX=(targetPosition[0]-targetPose->position[0])*targetPose->direction[1];
            const float targetY=(targetPosition[1]-targetPose->position[1])*targetPose->direction[0];
            float ownLateral=((ownX-ownY)-authoredLateral(first))+first->lateralDelta;
            float targetLateral=((targetX-targetY)-authoredLateral(target))+target->lateralDelta;
            if(driverLaneSourceOrderedContext(driver)){
                // Source predecessors are spline history, not the present
                // car's cross-section. Measure both actors against the same
                // finite authored lane used by BuildPoints. A one-point end
                // has only its original cross-section and keeps that value.
                (void)driverLaneSourceLateral(*points,ownPosition,&ownLateral);
                (void)driverLaneSourceLateral(*points,targetPosition,&targetLateral);
            }
            const float distance=fabsf(ownLateral-targetLateral)-perception->lateralExtent;
            clearance=distance-neighbor->effectiveHalfExtents[0];
        }
    }
    float margin=2.0f;
    if(perception->movement->bindings.owner->driverInfo->driverClass!=3){
        const int32_t offroad=neighbor->movement->bindings.owner->driverInfo->driverClass==3;
        const float threshold=offroad?driver->environment->tuning->offroadStationaryPassSpeed:
            driver->environment->tuning->stationaryPassSpeed;
        if(fabsf(neighbor->movement->bindings.state->speed)<=threshold)margin=6.0f;
        else if(neighbor->movement->bindings.player)margin=1.5f;
    }
    return maximumFinite(clearance,margin);
}
#include "indep/inc/PsychoDriver.hpp"
int32_t driverLanePlanRoadGoal(const DriverAIGoal* goal,DriverCommand* command,
    const DriverAIRoadState* road,DriverAIPerception* perception,DriverAIBase* driver,int32_t mode)
{
    if(!driverAIGoalUsesRoad(goal->kind)){
        driver->result=CAR_DRIVER_INVALID_BINDING;
        return 0;
    }
    const int32_t now=driver->physics.movement->bindings.environment->clock->worldTimer;
    driverCommandCopy(command,&driver->controls->command);
    driverCommandAdvance(command,driver->physics.movement->bindings.state,now,0.0f);
    const int32_t allowed=driverLaneGoalAllowed(goal,road,perception,driver->physics.routeVehicleClass);
    CarDriverResult result;
    if(allowed){
        DriverAIRoadState selected=*road;
        const int32_t lane=driverAILaneForClass(goal->kind,driver->physics.routeVehicleClass);
        driverAIRoadSetLane(&selected,lane,0,now);
        result=driverLaneBuildRoad(command,&selected,perception,mode,1,driver);
    }else result=driverLaneBuildRoad(command,road,perception,mode,1,driver);
    if(result!=CAR_DRIVER_OK){driver->result=result;return 0;}
    driver->planningTarget=NULL;
    return allowed;
}
int32_t driverLaneEvaluateRoadGoal(const DriverAIGoal* goal,DriverCommand* command,
    const DriverAIRoadState* road,DriverAIPerception* perception,DriverAIBase* driver,int32_t mode,float horizon,
    float* speed,CarMovement** collision,float* time)
{
    *speed=-1.0f;
    *collision=NULL;
    *time=99999.0f;
    if(!driverLanePlanRoadGoal(goal,command,road,perception,driver,mode))return 0;
    *speed=driverCommandPlanSpeed(command,&driver->physics);
    if(!(-1.0f<*speed))return 0;
    driver->planningTarget=NULL;
    *collision=driverCollisionPredictNeighbors(driver,command,perception,road,horizon,time,
        driver->environment->simulation->world);
    return horizon<*time;
}
static void copyGoal(DriverAIGoal* destination,const DriverAIGoal* source)
{
    driverAIGoalSet(destination,source->kind,source->target,source->parameter);
}
int32_t driverLaneConsiderGoal(const DriverAIGoal* goal,int32_t followTarget,
    const DriverAIRoadState* road,DriverAIPerception* perception,DriverAIBase* driver,
    DriverLaneSearch* search,CarMovement* previousCollision,float horizon)
{
    if(perception->movement->bindings.owner->driverInfo->driverClass==3&&
       driver->environment->tuning->predictionWideBounds){
        if(!driverAIGoalUsesTarget(goal->kind)||
           (goal->target->bindings.owner->driverInfo->driverClass!=2&&!goal->target->bindings.player))return 0;
    }
    float speed=-1.0f;
    search->collision=NULL;search->collisionTime=99999.0f;
    const int32_t clear=driverLaneEvaluateGoal(goal,&search->candidateCommand,road,perception,driver,
        0,followTarget,horizon,&speed,&search->collision,&search->collisionTime);
    if(clear&&search->bestSpeed<speed){
        search->accepted=1;
        copyGoal(&search->bestGoal,goal);
        driverCommandCopy(&search->bestCommand,&search->candidateCommand);
        search->followTarget=0;search->bestSpeed=speed;
    }
    const int32_t usable=!(fabsf(speed-(-1.0f))<=0.0010000000474974513f);
    if(driverAIGoalUsesTarget(goal->kind)&&goal->parameter==0&&goal->target==previousCollision&&followTarget){
        copyGoal(&search->fallbackGoal,goal);
        driverCommandCopy(&search->fallbackCommand,&search->candidateCommand);
        search->fallbackTime=search->collisionTime;
    }
    return usable;
}
int32_t driverLaneSelectGoal(DriverAIGoal* goal,DriverCommand* command,
    const DriverAIRoadState* road,DriverAIPerception* perception,DriverAIBase* driver,
    int32_t* followTarget,int32_t tryCurrent,float horizon)
{
    DriverLaneSearch search;
    driverCommandInitialize(&search.fallbackCommand);
    driverCommandInitialize(&search.bestCommand);
    driverCommandInitialize(&search.candidateCommand);
    driverAIGoalInitialize(&search.bestGoal);driverAIGoalInitialize(&search.fallbackGoal);
    search.accepted=0;search.followTarget=0;search.bestSpeed=-1.0f;search.fallbackTime=99999.0f;
    search.collision=NULL;search.collisionTime=99999.0f;
    DriverAIGoal current;
    driverAIGoalInitialize(&current);
    driverAIGoalSet(&current,driverLaneSelectorForIndex(road->lane),NULL,0);
    if(driverLaneGoalAllowed(goal,road,perception,driver->physics.routeVehicleClass))copyGoal(&current,goal);
    CarMovement* previousCollision=NULL;
    float currentSpeed=-1.0f,currentTime=99999.0f;
    if(tryCurrent){
        int32_t follow=0;
        if(driverAIGoalUsesTarget(current.kind)){
            DriverAINeighbor* neighbor=driverPerceptionFind(perception,current.target);
            if(neighbor){
                const int32_t side=driverLanePreferredPassingSide(neighbor,perception,road);
                follow=side?current.kind==5:current.kind==6;
            }
        }
        driverLaneConsiderGoal(&current,follow,road,perception,driver,&search,NULL,horizon);
        currentSpeed=search.bestSpeed;currentTime=search.collisionTime;
        previousCollision=search.collision;
        if(follow&&current.target==search.collision){
            search.fallbackGoal=current;
            driverCommandCopy(&search.fallbackCommand,&search.candidateCommand);
        }
    }
    DriverAIGoal candidate;
    driverAIGoalInitialize(&candidate);
    const int32_t count=driver->environment->tuning->laneCandidateCount;
    for(int32_t selector=1;!search.accepted&&selector<=count;++selector){
        driverAIGoalSet(&candidate,selector,NULL,0);
        if(tryCurrent&&driverLaneGoalsMatch(&candidate,&current))continue;
        driverLaneConsiderGoal(&candidate,0,road,perception,driver,&search,previousCollision,horizon);
    }
    if(!search.accepted){
        for(int32_t index=0;index<perception->count;++index){
            const DriverAINeighbor* neighbor=&perception->neighbors[index];
            if(!driverCollisionNeighborEligible(neighbor,perception))continue;
            const int32_t side=driverLanePreferredPassingSide(neighbor,perception,road);
            int32_t usable=0;
            driverAIGoalSet(&candidate,5,neighbor->movement,0);
            if(!tryCurrent||!driverLaneGoalsMatch(&candidate,&current))
                usable=driverLaneConsiderGoal(&candidate,side,road,perception,driver,&search,previousCollision,horizon)!=0;
            driverAIGoalSet(&candidate,6,neighbor->movement,0);
            if(!tryCurrent||!driverLaneGoalsMatch(&candidate,&current)){
                const int32_t evaluated=driverLaneConsiderGoal(&candidate,side^1,road,perception,driver,&search,previousCollision,horizon);
                usable=usable||evaluated!=0;
            }
            if(!usable){
                const float* other=neighbor->movement->bindings.state->velocity;
                const float* own=perception->movement->bindings.state->velocity;
                const float first=other[0]*own[0];
                const float second=other[1]*own[1];
                if(first+second<0.0f){
                    driverAIGoalSet(&candidate,side?5:6,neighbor->movement,1);
                    driverLaneConsiderGoal(&candidate,1,road,perception,driver,&search,previousCollision,horizon);
                }
            }
        }
    }
    if(search.accepted){
        copyGoal(goal,&search.bestGoal);driverCommandCopy(command,&search.bestCommand);
        *followTarget=search.followTarget;
    }else if(driverLaneGoalAllowed(&search.fallbackGoal,road,perception,driver->physics.routeVehicleClass)&&
             currentTime-0.10000000149011612f<=search.fallbackTime){
        copyGoal(goal,&search.fallbackGoal);driverCommandCopy(command,&search.fallbackCommand);*followTarget=1;
    }else if(!(fabsf(currentSpeed-(-1.0f))<=0.0010000000474974513f)){
        copyGoal(goal,&current);driverLanePlanGoal(&current,command,road,perception,driver,1);*followTarget=0;
    }else{
        driverAIGoalSet(goal,driverLaneSelectorForIndex(road->lane),NULL,0);
        const CarDriverResult result=driverLaneBuildRoad(command,road,perception,1,1,driver);
        if(result!=CAR_DRIVER_OK)driver->result=result;
        *followTarget=0;search.accepted=0;
    }
    const CarDriverResult published=driverLanePublishTarget(goal,driver,*followTarget,perception);
    if(published!=CAR_DRIVER_OK)driver->result=published;
    return search.accepted;
}
int32_t driverLaneAvoidNeighbor(DriverAIGoal* goal,DriverCommand* command,int32_t* followTarget,
    const DriverAINeighbor* neighbor,const DriverAIRoadState* road,DriverAIPerception* perception,
    DriverAIBase* driver,int32_t tryCurrent,float horizon)
{
    const int32_t side=driverLanePreferredPassingSide(neighbor,perception,road);
    DriverCommand original;
    driverCommandCopy(&original,command);
    DriverAIGoal current;
    driverAIGoalInitialize(&current);
    if(goal->kind)copyGoal(&current,goal);
    const float threshold=driver->environment->tuning->stationaryPassSpeed;
    const int32_t moving=threshold<neighbor->movement->bindings.state->speed||
        threshold<perception->movement->bindings.state->speed;
    float speed=-1.0f,time=99999.0f;
    CarMovement* collision=NULL;
    int32_t accepted=0;
    if(tryCurrent&&(!driverAIGoalUsesRoad(current.kind)||moving)&&
       driverLaneGoalAllowed(&current,road,perception,driver->physics.routeVehicleClass)&&
       (!driverAIGoalUsesTarget(current.kind)||current.target==neighbor->movement)){
        int32_t follow=0;
        if(current.kind==5)follow=side;
        if(current.kind==6)follow=side^1;
        driverCommandCopy(command,&original);
        if(driverLaneEvaluateGoal(&current,command,road,perception,driver,0,follow,horizon,&speed,&collision,&time)){
            accepted=1;*followTarget=follow;
        }
    }
    DriverAIGoal candidate;
    driverAIGoalInitialize(&candidate);
    const int32_t count=driver->environment->tuning->laneCandidateCount;
    for(int32_t selector=1;!accepted&&moving&&selector<=count;++selector){
        driverAIGoalSet(&candidate,selector,NULL,0);
        if(tryCurrent&&driverLaneGoalsMatch(&candidate,&current))continue;
        driverCommandCopy(command,&original);
        if(driverLaneEvaluateGoal(&candidate,command,road,perception,driver,0,0,horizon,&speed,&collision,&time)){
            copyGoal(goal,&candidate);accepted=1;*followTarget=0;
        }
    }
    if(!accepted){
        DriverAIGoal alternatives[2];
        for(int index=0;index<2;++index){
            driverAIGoalInitialize(&alternatives[index]);
            driverAIGoalSet(&alternatives[index],index==0?(side?5:6):(side?6:5),neighbor->movement,0);
        }
        for(int index=0;index<2&&!accepted;++index){
            const DriverAIGoal* next=&alternatives[index];
            if(tryCurrent&&driverLaneGoalsMatch(next,&current))continue;
            if(!moving&&!driverLaneTargetHasRoom(next,neighbor,perception))continue;
            driverCommandCopy(command,&original);
            const int32_t follow=index==0;
            if(driverLaneEvaluateGoal(next,command,road,perception,driver,0,follow,horizon,&speed,&collision,&time)){
                copyGoal(goal,next);accepted=1;*followTarget=follow;
            }
        }
    }
    if(!accepted){
        DriverAIGoal fallback;
        driverAIGoalInitialize(&fallback);
        if(driverLaneGoalAllowed(&current,road,perception,driver->physics.routeVehicleClass))copyGoal(&fallback,&current);
        else driverAIGoalSet(&fallback,driverLaneSelectorForIndex(road->lane),NULL,0);
        driverLanePlanGoal(&fallback,command,road,perception,driver,1);
        copyGoal(goal,&fallback);
    }
    const CarDriverResult published=driverLanePublishTarget(goal,driver,*followTarget,perception);
    if(published!=CAR_DRIVER_OK)driver->result=published;
    return accepted;
}
void driverAIGoalInitialize(DriverAIGoal* goal)
{
    goal->kind=0;goal->target=NULL;goal->parameter=0;
}

namespace {
// Typed port of the PC car_corridor_{sampling,road,target,static_shapes,
// body,bounds}.cpp chain. These local calculation coordinates are PC physical
// X/Y-up/Z; live objects and the public result remain native world XYZ.
using SourceVector=std::array<float,3>;
SourceVector sourceSubtract(const SourceVector& a,const SourceVector& b)
{return {a[0]-b[0],a[1]-b[1],a[2]-b[2]};}
float sourceDot(const SourceVector& a,const SourceVector& b)
{return (a[0]*b[0]+a[1]*b[1])+a[2]*b[2];}
float sourceLength(const SourceVector& a){return std::sqrt(sourceDot(a,a));}
void sourceNormalize(SourceVector& a){const float length=sourceLength(a);if(length!=0)for(auto& v:a)v/=length;}
int sourceCorridorLane(float projection)
{return std::clamp(static_cast<int>(std::floor(static_cast<float>(double(projection)+.5)))+20,0,39);}
int sourceCollisionCell(float coordinate)
{return std::clamp(static_cast<int>(std::nearbyint(double(static_cast<float>(double(coordinate)*double(.02f)+32.0)))),0,63);}

struct SourceCorridor {
    const DriverSourceCorridorRequest& request;
    std::array<float,40> costs{},distances{},times{},closing{};
    SourceVector position{},velocity{},forward{},lateral{};
    float speed{},horizon{},targetDistance{},offset{};
    int centerLane{20},targetLane{20},lastRoadSample{};
    DriverSourceCorridorResult& result;
    SourceCorridor(const DriverSourceCorridorRequest& r,DriverSourceCorridorResult& out)
        :request(r),horizon(r.horizon),result(out){}

    SourceVector physical(const float* native) const
    {return {native[1]*request.path->lateralHandedness,native[2],-native[0]};}
    void native(const SourceVector& value,float* out) const
    {out[0]=-value[2];out[1]=value[0]*request.path->lateralHandedness;out[2]=value[1];}
    int lane(const SourceVector& point) const{return sourceCorridorLane(sourceDot(sourceSubtract(point,position),lateral));}
    bool sample(int index,SourceVector& left,SourceVector& right,SourceVector& across,
        SourceVector& along,SourceVector& center) const
    {
        DriverSourceRoadSample a{},b{};
        if(!request.path->sample(request.path->context,index,&a) ||
           !request.path->sample(request.path->context,index+1,&b))return false;
        left=physical(a.boundary15);right=physical(a.boundary12);
        if(request.path->direction<0)std::swap(left,right);
        center=physical(a.preferredCenter);
        along=sourceSubtract(physical(b.preferredCenter),center);
        if(sourceLength(along)==0)along=physical(a.tangent);else sourceNormalize(along);
        across={along[2],0,-along[0]};return true;
    }
    int nearest(const SourceVector& point) const
    {
        float best=10000;int selected=0;
        for(int index=request.path->minimumOffset;index<request.path->length && index<100;++index) {
            DriverSourceRoadSample p{};
            if(!request.path->sample(request.path->context,index,&p))continue;
            const float distance=sourceLength(sourceSubtract(point,physical(p.rawCenter)));
            if(distance<best){best=distance;selected=index;}
        }
        return selected;
    }
    void blendAxes()
    {
        SourceVector edge{},aCenter{},bCenter{},aForward{},bForward{},aLateral{},bLateral{};
        sample(offset>0,edge,edge,aLateral,aForward,aCenter);
        sample(offset>0?0:-1,edge,edge,bLateral,bForward,bCenter);
        const float half=sourceLength(sourceSubtract(aCenter,bCenter))*.5f;
        if(half!=0) {
            const float first=1-std::min(1.0f,std::fabs(offset)/half),second=1-first;
            const float aWeight=offset>0?second:first,bWeight=offset>0?first:second;
            for(int axis=0;axis<3;++axis) {
                aLateral[axis]=bLateral[axis]*bWeight+aLateral[axis]*aWeight;
                aForward[axis]=bForward[axis]*bWeight+aForward[axis]*aWeight;
            }
            sourceNormalize(aLateral);sourceNormalize(aForward);
        }
        forward=aForward;lateral=aLateral;
    }
    bool measureRoad()
    {
        SourceVector left{},right{},across{},along{},point{};
        const bool nonnegative=offset>=0;const int first=nonnegative?2:1;
        if(!sample(nonnegative?1:0,left,right,across,along,point) || lane(left)==lane(right))return false;
        constexpr double turns=1.0/6.28318530717958647692;
        const float heading=static_cast<float>(std::atan2(double(along[0]),double(along[2]))*turns);
        float distance=sourceDot(along,sourceSubtract(point,position));
        for(lastRoadSample=first;lastRoadSample<request.path->measurementLength;++lastRoadSample) {
            SourceVector a{},b{},c{},nextForward{},next{};
            if(!sample(lastRoadSample,a,b,c,nextForward,next))continue;
            const float length=sourceLength(sourceSubtract(next,point));
            if(length==0)continue;distance+=length;
            const float turn=static_cast<float>(std::atan2(double(nextForward[0]),double(nextForward[2]))*turns)-heading;
            if(distance>=speed*horizon || turn>.125f || turn<-.125f)break;
            point=next;
        }
        if(distance<=0)return false;
        distances.fill(distance);times.fill(std::min(distance/speed,horizon));return true;
    }
    void scoreTarget(SourceVector target)
    {
        const int at=nearest(target);
        if(at>lastRoadSample) {
            SourceVector a{},b{},c{},d{},far{},near{};
            sample(at,a,b,c,d,far);sample(lastRoadSample,a,b,c,d,near);
            for(int axis=0;axis<3;++axis)target[axis]=target[axis]-far[axis]+near[axis];
        }
        targetLane=lane(target);float weight=.9f;
        for(int i=targetLane-1;i>=0;--i){costs[i]+=request.bestPenalty*weight;weight*=.9f;}
        costs[targetLane]+=request.bestPenalty;weight=.9f;
        for(int i=targetLane+1;i<40;++i){costs[i]+=request.bestPenalty*weight;weight*=.9f;}
        targetDistance=sourceDot(sourceSubtract(target,position),forward);
        if(!(targetDistance>0))targetDistance=horizon*speed;
    }
    bool onRoad(const SourceVector& point) const
    {
        SourceVector left{},right{},across{},along{},center{};
        if(!sample(nearest(point),left,right,across,along,center))return false;
        const float projected=sourceDot(sourceSubtract(point,center),across);
        return projected<=sourceLength(sourceSubtract(left,center)) &&
            projected>=-sourceLength(sourceSubtract(right,center));
    }
    void scoreStaticShapes()
    {
        const auto* environment=request.movement->bindings.environment;
        const auto* surface=environment?environment->contact.terrain:nullptr;
        const auto* topology=surface?surface->topology:nullptr;
        if(!topology || !topology->sourceStaticCells || !topology->sourceStaticReferences || speed<=0)return;
        const int x0=sourceCollisionCell(position[0]),z0=sourceCollisionCell(position[2]);
        const float range=speed*horizon;
        for(int x=x0-4;x<=x0+4;++x)for(int z=z0-4;z<=z0+4;++z) {
            if(x<0 || x>=64 || z<0 || z>=64)continue;
            const auto& cell=topology->sourceStaticCells[x*64+z];
            for(uint32_t item=0;item<cell.count;++item) {
                const auto index=topology->sourceStaticReferences[cell.first+item];
                hp2::Require(index<topology->importedStaticCount,"Source corridor static cell lost its shape owner");
                const auto& shape=topology->importedStatics[index];
                std::array<SourceVector,4> vertices{};SourceVector center{};
                for(int corner=0;corner<4;++corner) {
                    const float point[3]{shape.corners[corner][0],shape.corners[corner][1],0};
                    vertices[corner]=physical(point);
                }
                const float partialX=static_cast<float>(double(vertices[1][0])+vertices[0][0]+vertices[2][0]);
                const float sumZ=static_cast<float>(double(vertices[1][2])+vertices[0][2]+vertices[2][2]+vertices[3][2]);
                center[0]=static_cast<float>((double(partialX)+vertices[3][0])*.25f);center[2]=sumZ*.25f;
                center[1]=position[1];const float distance=sourceDot(sourceSubtract(center,position),forward);
                if(distance<0 || distance>range || !onRoad(center))continue;
                int first=lane(center),last=first;
                for(const auto& v:vertices){first=std::min(first,lane(v));last=std::max(last,lane(v));}
                first=std::max(first-3,0);last=std::min(last+3,39);
                if(first<=targetLane && targetLane<=last)continue;
                const float cost=(1-distance/range)*request.wallsPenalty;
                for(int i=first;i<=last;++i)if(distance<distances[i]) {
                    costs[i]=cost*costs[i]>0?cost+costs[i]:cost;distances[i]=distance;
                }
            }
        }
    }
    void scoreRoad(bool includeStatic=true)
    {
        SourceVector left{},right{},a{},b{},c{};
        if(speed+speed>0 && sample(offset>=0,left,right,a,b,c)) {
            int first=lane(left),last=lane(right);if(first>last)std::swap(first,last);
            if(first!=last) {
                float cost=request.wallsPenalty;
                for(int i=first;i>=0;--i){costs[i]+=cost;cost*=1.05f;}
                cost=request.wallsPenalty;
                for(int i=last;i<40;++i){costs[i]+=cost;cost*=1.05f;}
                if(includeStatic)scoreStaticShapes();
            }
        }
        const float penalty=std::max(request.wallsPenalty,-.5f*request.movement->bindings.state->forwardSpeed);
        if(!sample(offset>0,left,right,a,b,c))return;
        int first=lane(left),last=lane(right);if(first>last)std::swap(first,last);if(first==last)return;
        if(first<37)costs[first+3]+=penalty*.25f;if(first<38)costs[first+2]+=penalty*.5f;if(first<39)costs[first+1]+=penalty;
        if(last>0)costs[last-1]+=penalty;if(last>1)costs[last-2]+=penalty*.5f;if(last>2)costs[last-3]+=penalty*.25f;
    }
    std::array<SourceVector,4> corners(const CarMovement& movement,bool wheelPoints) const
    {
        const auto& state=*movement.bindings.state;
        const auto* shape=movement.bindings.ownerMotion->collision->shape;
        std::array<SourceVector,4> out{};
        for(int i=0;i<4;++i) {
            float local[3]{},point[3]{};
            if(wheelPoints) {
                hp2::Require(state.wheelInfo,"Source corridor car has no physical wheel definitions");
                std::copy_n(state.wheelInfo[i].mountPosition,3,local);
            } else {
                local[0]=(i&1)?shape->localMaximum[0]:shape->localMinimum[0];
                local[1]=(i&2)?shape->localMaximum[1]:shape->localMinimum[1];
            }
            eMulVector3(point,state.orientation,local);
            for(int axis=0;axis<3;++axis)point[axis]+=state.position[axis];
            out[i]=physical(point);out[i][1]-=state.position[2];
        }
        return out;
    }
    std::pair<int,int> bodyLanes(const SourceVector& point,const std::array<SourceVector,4>& points,int margin) const
    {
        int first=lane(point),last=first;
        for(const auto& p:points){first=std::min(first,lane(p));last=std::max(last,lane(p));}
        return {std::max(first-margin,0),std::min(last+margin,39)};
    }
    std::pair<float,float> extents(const CarMovement& movement) const
    {
        const auto* shape=movement.bindings.ownerMotion->collision->shape;
        return {std::max(std::fabs(shape->localMinimum[1]),std::fabs(shape->localMaximum[1])),
            std::max(std::fabs(shape->localMinimum[0]),std::fabs(shape->localMaximum[0]))};
    }
    void applyBody(CarMovement& other)
    {
        auto point=physical(other.bindings.state->position);point[1]=0;
        const float distance=sourceDot(sourceSubtract(point,position),forward);if(distance<=0)return;
        const float relative=sourceDot(sourceSubtract(velocity,physical(other.bindings.state->velocity)),forward);
        if(relative<=0)return;const float time=distance/relative;if(time<=0 || time>horizon)return;
        const float penalty=(1-time/horizon)*request.bodyPenalty;
        const auto range=bodyLanes(point,corners(other,false),3);
        for(int i=range.first;i<=range.second;++i)if(distance<distances[i]) {
            costs[i]=penalty*costs[i]>0?penalty+costs[i]:penalty;distances[i]=distance;
            if(penalty<0)closing[i]=relative;times[i]=std::min(times[i],time);
        }
        if(range.first<=centerLane && centerLane<=range.second) {
            result.closingCar=&other;result.closingSpeed=relative;result.closingDistance=distance;
        }
    }
    void applyCar(CarMovement& other)
    {
        if(request.nearCarMargin<=0 || request.carPenalty==0)return;
        auto point=physical(other.bindings.state->position);point[1]=0;
        const float ownLength=extents(*request.movement).second,otherLength=extents(other).second;
        float distance=sourceDot(sourceSubtract(point,position),forward);
        if(distance<=-ownLength || distance>ownLength+otherLength+request.nearCarMargin)return;
        distance=std::max(distance,0.0f);
        const auto range=bodyLanes(point,corners(other,true),2);
        for(int i=range.first;i<=range.second;++i)costs[i]+=request.carPenalty;
        if(range.first<=centerLane && centerLane<=range.second && distance>0) {
            result.followingCar=&other;result.followingDistance=distance;
        }
    }
    void restrictSide(CarMovement& other)
    {
        const auto& own=*request.movement->bindings.state;
        const auto* otherPosition=other.bindings.state->position;
        const float delta[3]{otherPosition[0]-own.position[0],otherPosition[1]-own.position[1],otherPosition[2]-own.position[2]};
        const auto a=extents(*request.movement),b=extents(other);
        const float x=-request.path->lateralHandedness*((delta[0]*own.orientation[4]+delta[1]*own.orientation[5])+delta[2]*own.orientation[6]);
        const float z=(delta[0]*own.orientation[0]+delta[1]*own.orientation[1])+delta[2]*own.orientation[2];
        if(std::fabs(z)>a.second+b.second+3 || std::fabs(x)>a.first+b.first+3)return;
        if(x>=0){for(int i=centerLane+1;i<40;++i)costs[i]+=request.sideRestrictionPenalty;}
        else for(int i=0;i<centerLane;++i)costs[i]+=request.sideRestrictionPenalty;
    }
    void scoreCars()
    {
        if(!request.simulation || !request.simulation->world)return;
        // Native hidden/NIS/respawn ownership is represented by the existing
        // collision lock. Reuse its actual admission predicate in place of
        // the PC body's transient collision-suppression cell.
        const auto* ownCollision=request.movement->bindings.ownerMotion->collision;
        if(!ownCollision || !carCollisionAllowsControl(ownCollision))return;
        struct Other {CarMovement* movement{};float distance{};};
        std::array<Other,WORLD_MAX_CARS> ordered{};size_t count=0;
        const auto* world=request.simulation->world;
        for(int i=0;i<world->totalCars;++i) {
            auto* car=world->carTable[i];auto* movement=car?car->Movement():nullptr;
            if(!movement || movement==request.movement || !movement->bindings.state ||
               !movement->bindings.ownerMotion || !movement->bindings.ownerMotion->actionEnabled ||
               !movement->bindings.ownerMotion->collision)continue;
            if(!carCollisionAllowsControl(movement->bindings.ownerMotion->collision))continue;
            if(request.path->neighboringSection && !request.path->neighboringSection(request.path->context,movement))continue;
            const float distance=sourceLength(sourceSubtract(physical(movement->bindings.state->position),position));
            if(distance>500)continue;
            hp2::Require(count<ordered.size(),"Source corridor neighbours exceed the live World car table");
            ordered[count++]={movement,distance};
        }
        std::stable_sort(ordered.begin(),ordered.begin()+count,[](const auto& a,const auto& b){return a.distance<b.distance;});
        for(size_t i=0;i<count;++i){applyBody(*ordered[i].movement);applyCar(*ordered[i].movement);restrictSide(*ordered[i].movement);}
    }
    void scoreSide()
    {
        if(!request.sideEnabled)return;
        DriverSourceRoadSample p{};if(!request.path->sample(request.path->context,0,&p))return;
        const int at=lane(physical(p.rawCenter));
        if(request.traffic){
            const auto* route=request.movement->bindings.route;
            const bool nativeRight=route && (route->sourceRoadFlags&2u) &&
                route->nativePreparedInputVersion>=33u && !route->sourceReflectLegacyY;
            // Keep the PC collision/static-cell coordinate transform. Only
            // the native drive-side preference changes with the world frame.
            if(nativeRight)for(int i=at;i<40;++i)costs[i]+=request.sidePenalty;
            else for(int i=at;i>=0;--i)costs[i]+=request.sidePenalty;
        }
        else for(int i=at;i<40;++i)costs[i]+=request.sidePenalty;
    }
    void scoreSpikes()
    {
        const auto* pursuit=request.simulation?request.simulation->pursuit:nullptr;
        if(!request.spikesEnabled || !pursuit || !pursuit->spikes)return;
        // PS2 strips own an exact two-endpoint collision line, not the PC
        // spike object's four-corner box. Borrow that live native geometry;
        // the source one-lane safety margin and penalty remain unchanged.
        for(const auto* strip=pursuit->spikes->first;strip;strip=strip->next) {
            if(!strip->occupied || strip->segmentCount<=0)continue;
            float nativeCenter[4]{};pursuitSpikeStripCenter(strip,nativeCenter);
            auto center=physical(nativeCenter);center[1]=0;
            const float distance=sourceDot(sourceSubtract(center,position),forward);
            const float travelSpeed=std::max(speed,request.wantedSpeed);
            if(distance<=0 || travelSpeed<=0)continue;
            const float time=distance/travelSpeed;if(time<=0 || time>horizon)continue;
            if(request.path->minimumOffset<request.path->length && nearest(center)<0)continue;
            const float first[3]{strip->first[0],strip->first[1],0},second[3]{strip->second[0],strip->second[1],0};
            int minimum=std::min({lane(center),lane(physical(first)),lane(physical(second))});
            int maximum=std::max({lane(center),lane(physical(first)),lane(physical(second))});
            minimum=std::max(minimum-1,0);maximum=std::min(maximum+1,39);
            const float cost=(1-(.75f/horizon)*time)*-45.0f;
            for(int i=minimum;i<=maximum;++i) {
                distances[i]=std::min(distances[i],distance);costs[i]+=cost;
                if(cost<0)closing[i]=std::max(speed,0.0f);times[i]=std::min(times[i],time);
            }
        }
    }
    int selectLane() const
    {
        int right=centerLane,left=right;float score=costs[right];
        while(left>0 && score<=costs[left-1]){--left;score=costs[left];}
        score=costs[right];while(right+1<40 && score<=costs[right+1]){++right;score=costs[right];}
        if(!(costs[left]<costs[right]))right=left;
        return right;
    }
    void select()
    {
        const int right=selectLane();
        float distance=speed*horizon;
        for(const auto value:{times[centerLane]*speed,times[right]*speed,distances[centerLane],distances[right],targetDistance})
            if(!(distance<value))distance=value;
        if(!(distance>22))distance=22;
        SourceVector target{};
        for(int axis=0;axis<3;++axis)target[axis]=position[axis]+(float(right-20)*lateral[axis]+distance*forward[axis]);
        native(target,result.target);result.selectedLane=right;result.centerLane=centerLane;
    }
};
}

int32_t driverLaneSourceCorridor(const DriverSourceCorridorRequest* request,DriverSourceCorridorResult* result)
{
    if(!request || !result)return 0;
    *result={};std::copy_n(request->wanted,3,result->target);result->speed=request->wantedSpeed;
    if(!request->movement || !request->movement->bindings.state || !request->path || !request->path->sample ||
       request->path->length<=0 || request->horizon<=0)return 0;
    const auto& state=*request->movement->bindings.state;
    if(!request->movement->bindings.ownerMotion || !request->movement->bindings.ownerMotion->actionEnabled)return 0;
    if(state.forwardSpeed<=4.4703f || request->wantedSpeed<=4.4703f)return 0;
    hp2::Require(request->path->lateralHandedness==1 || request->path->lateralHandedness==-1,
        "Source corridor has no exact imported world frame");
    SourceCorridor corridor(*request,*result);
    corridor.position=corridor.physical(state.position);corridor.velocity=corridor.physical(state.velocity);
    DriverSourceRoadSample initial{};
    if(!request->path->sample(request->path->context,0,&initial))return 0;
    const float bodyForward[3]{state.orientation[0],state.orientation[1],state.orientation[2]};
    const auto physicalForward=corridor.physical(bodyForward);
    auto routeForward=corridor.physical(initial.tangent);
    routeForward[1]=0;sourceNormalize(routeForward);
    for(auto& v:routeForward)v*=static_cast<float>(request->path->direction);
    if(sourceDot(physicalForward,routeForward)<.5f)return 0;
    corridor.offset=-sourceDot(sourceSubtract(corridor.physical(initial.rawCenter),corridor.position),corridor.physical(initial.tangent));
    if(request->path->direction<0)corridor.offset=-corridor.offset;
    corridor.blendAxes();corridor.speed=sourceDot(corridor.velocity,corridor.forward);
    corridor.centerLane=corridor.lane(corridor.position);
    if(!corridor.measureRoad())return 0;
    // Compare with the SAME native goal and road/side limits, without
    // obstacles. The copy owns only small transient scoring arrays. Its
    // pure lane query never writes the borrowed result or consumes RNG.
    auto baseline=corridor;
    baseline.scoreTarget(baseline.physical(request->wanted));baseline.scoreRoad(false);baseline.scoreSide();
    const int plannedLane=baseline.selectLane();
    corridor.scoreTarget(corridor.physical(request->wanted));corridor.scoreRoad();corridor.scoreCars();corridor.scoreSpikes();corridor.scoreSide();corridor.select();
    result->requiresPhysical=result->selectedLane!=plannedLane ||
        corridor.distances[plannedLane]<baseline.distances[plannedLane] ||
        corridor.times[plannedLane]<baseline.times[plannedLane] || result->followingCar || result->closingCar;
    return 1;
}
