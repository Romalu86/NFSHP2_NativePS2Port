#include "indep/inc/DriveTarget.hpp"
#include "indep/inc/Replay.hpp"
#include "bware/inc/bWare.hpp"
#include "indep/inc/AICarController.hpp"
#include "bware/inc/bMath.hpp"
#include "bware/inc/bMath.hpp"
#include "bware/inc/bMath.hpp"
#include "indep/inc/DriveTarget.hpp"

#include <math.h>
#include <string.h>
#include <cmath>
#include <algorithm>
#include <limits>
#include <array>
#include <vector>
#include <queue>
#include <new>
#include <functional>

// Complete PAL21BA50..21BBAC. The source stores route/point indices in
// parallel narrow arrays; native commands borrow exactly those road owners.
void driverCommandSnapshot(DriverCommand* command,const CarRecoveryPointRegistry* registry,
    ReplaySnapshot* snapshot)
{
    const bool explicitBanks=registry && registry->route && (registry->route->sourceRoadFlags&16u);
    if(explicitBanks && (snapshot->wireFormat!=REPLAY_SNAPSHOT_NATIVE || snapshot->nativeStateVersion<19u)) {
        snapshot->result=REPLAY_SNAPSHOT_NONCANONICAL_EXTENSION;
        return;
    }
    replaySnapshotBeginSection(snapshot,nullptr,"DriveTarget");
    replaySnapshotMoveUnsigned(snapshot,&command->roadFlags,1);
    replaySnapshotMoveInteger(snapshot,&command->count,1);
    replaySnapshotMoveInteger(snapshot,&command->closestPoint,1);
    replaySnapshotMoveInteger(snapshot,&command->closestTicks,4);
    replaySnapshotMoveInteger(snapshot,&command->adjustmentTicks,4);
    replaySnapshotMoveFloat(snapshot,&command->length);
    replaySnapshotMoveInteger(snapshot,&command->lastSpeedPoint,1);
    hp2::Require(command->count>=0 && command->count<=DRIVER_COMMAND_CAPACITY,
        "Replay DriveTarget count exceeds its actual source capacity");
    for(int32_t i=0;i<command->count;++i) {
        auto& point=command->points[i];
        int16_t poseIndex=-1;
        int32_t groupId=-1;
        if(!snapshot->restoring && point.road.group) {
            groupId=point.road.group->id;
            if(point.road.pose) {
                int32_t found=-1;
                for(int32_t index=0;index<point.road.group->poseCount;++index)
                    if(&point.road.group->poses[index]==point.road.pose){found=index;break;}
                hp2::Require(found>=0 && found<=32767,"Replay DriveTarget pose is not in its retained route");
                poseIndex=static_cast<int16_t>(found);
            }
        }
        replaySnapshotMoveData(snapshot,point.position,12,-1,0);
        replaySnapshotMoveData(snapshot,&poseIndex,2,2,1);
        replaySnapshotMoveFloat(snapshot,&point.targetSpeed);
        // PCR1v2 admits authored groups128..254. Their signed one-byte
        // value would become the absent-owner sentinel on restoration.
        // Keep the original narrow payload for PAL/PCR1v1 commands.
        if(explicitBanks) {
            int16_t stored=static_cast<int16_t>(groupId);
            replaySnapshotMoveData(snapshot,&stored,2,2,1);
            if(snapshot->restoring)groupId=stored;
        } else {
            int8_t stored=static_cast<int8_t>(groupId);
            replaySnapshotMoveData(snapshot,&stored,1,1,1);
            if(snapshot->restoring)groupId=stored;
        }
        replaySnapshotMoveInteger(snapshot,&point.laneIndex,1);
        if(snapshot->restoring) {
            point.road={nullptr,nullptr};
            if(groupId>=0) {
                for(size_t index=0;index<registry->groupCount;++index)
                    if(registry->groups[index].id==groupId){point.road.group=&registry->groups[index];break;}
                hp2::Require(point.road.group,"Replay DriveTarget route id is unavailable");
                if(poseIndex>=0) {
                    hp2::Require(poseIndex<point.road.group->poseCount,"Replay DriveTarget pose index is out of bounds");
                    point.road.pose=&point.road.group->poses[poseIndex];
                }
            }
        }
    }
    replaySnapshotEndSection(snapshot);
}

DriverCommand* driverCommandCopy(DriverCommand* output,const DriverCommand* input)
{
    *output=*input;
    return output;
}

int32_t driverCommandLastSegment(const DriverCommand* command)
{
    return command->lastSpeedPoint==-1?command->count-2:command->lastSpeedPoint-1;
}

void driverCommandAppend(DriverCommand* command,const float point[4],
                          const CarRecoverySelection* road,int32_t laneIndex,
                          int32_t rejectBacktracking,const VehicleState* vehicle)
{
    if(command->count>=DRIVER_COMMAND_CAPACITY)return;
    if(rejectBacktracking){
        if(command->count>=2){
            float previous[4],next[4];
            for(int axis=0;axis<4;++axis){
                previous[axis]=command->points[command->count-1].position[axis]-
                    command->points[command->count-2].position[axis];
                next[axis]=point[axis]-command->points[command->count-1].position[axis];
            }
            if(driverCommandDotThree(previous,next)<0.0f)return;
        }else if(vehicle&&!driverCommandPointAhead(point,vehicle,0.0f))return;
    }
    DriverCommandPoint* added=&command->points[command->count];
    memcpy(added->position,point,sizeof(added->position));
    added->road=road?*road:CarRecoverySelection{NULL,NULL};
    added->laneIndex=laneIndex;
    command->closestTicks=0;
    command->adjustmentTicks=0;
    added->targetSpeed=0.0f;
    if(command->count>0)
        command->length=command->length+driverCommandDistanceThree(point,command->points[command->count-1].position);
    ++command->count;
}

void driverCommandRecalculateLength(DriverCommand* command)
{
    command->length=0.0f;
    for(int32_t index=1;index<command->count;++index)
        command->length=command->length+driverCommandDistanceThree(command->points[index-1].position,
                                                      command->points[index].position);
}

void driverCommandSetPoint(DriverCommand* command,int32_t index,const float point[4],
                            const CarRecoverySelection* road,int32_t laneIndex,float targetSpeed)
{
    if(index<0||command->count<=index)return;
    DriverCommandPoint* changed=&command->points[index];
    memcpy(changed->position,point,sizeof(changed->position));
    changed->road=road?*road:CarRecoverySelection{NULL,NULL};
    changed->laneIndex=laneIndex;
    changed->targetSpeed=targetSpeed;
    command->closestTicks=0;
    driverCommandRecalculateLength(command);
}

void driverCommandInsertFront(DriverCommand* command,int32_t count)
{
    if(count>=DRIVER_COMMAND_CAPACITY)return;
    for(int32_t index=command->count-count-1;index>=0;--index)
        command->points[index+count]=command->points[index];
    command->count+=count;
    if(command->count>DRIVER_COMMAND_CAPACITY)command->count=DRIVER_COMMAND_CAPACITY;
    for(int32_t index=0;index<count;++index){
        command->points[index].position[0]=0.0f;
        command->points[index].position[1]=0.0f;
        command->points[index].position[2]=0.0f;
        command->points[index].road=CarRecoverySelection{NULL,NULL};
        command->points[index].targetSpeed=0.0f;
    }
    command->adjustmentTicks=0;
    command->closestTicks=0;
}

void driverCommandTrimFront(DriverCommand* command,int32_t count,int32_t updateLength)
{
    if(count>=command->count)return;
    for(int32_t index=0;index<command->count-count;++index)
        command->points[index]=command->points[index+count];
    command->count-=count;
    command->closestTicks=0;
    command->adjustmentTicks=0;
    if(updateLength)driverCommandRecalculateLength(command);
}

float driverCommandLateralAccelerationLimit(const DriverCommand* command,const DriverPhysicsVehicle* vehicle,float speed)
{
    (void)command;(void)vehicle;(void)speed;
    return 30.0f;
}

void driverCommandResample(DriverCommand* command)
{
    if(command->count<3)return;
    hp2::Require(command->count<=DRIVER_COMMAND_CAPACITY,"DriveTarget resample exceeds point capacity");
    float differences[DRIVER_COMMAND_CAPACITY][4];
    float lengths[DRIVER_COMMAND_CAPACITY];
    float points[DRIVER_COMMAND_CAPACITY][4];
    double totalLength=0.0;
    for(int32_t index=0;index<command->count;++index)
        for(float coordinate:command->points[index].position)
            hp2::Require(std::isfinite(coordinate),"DriveTarget resample has a non-finite point");
    for(int32_t index=0;index<command->count-1;++index){
        for(int axis=0;axis<4;++axis){
            differences[index][axis]=bScalarAdd(command->points[index+1].position[axis],-command->points[index].position[axis]);
            hp2::Require(std::isfinite(differences[index][axis]),"DriveTarget resample delta exceeds finite range");
        }
        const float xx=bScalarMultiply(differences[index][0],differences[index][0]);
        const float yy=bScalarMultiply(differences[index][1],differences[index][1]);
        const float zz=bScalarMultiply(differences[index][2],differences[index][2]);
        lengths[index]=bScalarSquareRoot(bScalarAdd(bScalarAdd(xx,yy),zz));
        hp2::Require(std::isfinite(lengths[index]),"DriveTarget resample segment exceeds finite range");
        totalLength+=lengths[index];
    }
    const float commandLength=static_cast<float>(totalLength);
    hp2::Require(std::isfinite(commandLength),"DriveTarget resample length exceeds finite range");
    // Sample by index so rounding cannot drop the final interval. The
    // existing endpoints are exact, and repeated points add no distance.
    if(totalLength>0.0){
        const int32_t lastPoint=command->count-1;
        int32_t segment=0;
        double traversed=0.0;
        for(int32_t output=1;output<lastPoint;++output){
            const double distance=(totalLength*output)/lastPoint;
            while(segment<lastPoint-1 &&
                (lengths[segment]==0.0f || traversed+lengths[segment]<distance)){
                traversed+=lengths[segment++];
            }
            const float fraction=static_cast<float>((distance-traversed)/lengths[segment]);
            for(int axis=0;axis<4;++axis)
                points[output][axis]=command->points[segment].position[axis]+differences[segment][axis]*fraction;
        }
        for(int32_t output=1;output<lastPoint;++output)
            memcpy(command->points[output].position,points[output],sizeof(points[output]));
    }
    command->length=commandLength;
    command->adjustmentTicks=0;
    command->closestTicks=0;
}

float driverCommandDistanceThree(const float first[4],const float second[4])
{
    const float x=first[0]-second[0];
    const float y=first[1]-second[1];
    const float z=first[2]-second[2];
    const float xx=x*x;
    const float yy=y*y;
    const float zz=z*z;
    return sqrtf((xx+yy)+zz);
}

float driverCommandDotThree(const float first[4],const float second[4])
{
    const float x=first[0]*second[0];
    const float y=first[1]*second[1];
    const float z=first[2]*second[2];
    return (x+y)+z;
}

float driverCommandDistanceTwo(const float first[2],const float second[2])
{
    const float x=first[0]-second[0];
    const float y=first[1]-second[1];
    const float xx=x*x;
    const float yy=y*y;
    return sqrtf(xx+yy);
}


DriverCommand* driverCommandInitialize(DriverCommand* command)
{
    memset(command,0,sizeof(*command));
    command->lastSpeedPoint=-1;
    return command;
}

uint16_t driverCommandHeading(const DriverCommand* command,int32_t first)
{
    if(first<0)first=0;
    if(command->count-2<first)first=command->count-2;
    const float x=command->points[first+1].position[0]-command->points[first].position[0];
    const float y=command->points[first+1].position[1]-command->points[first].position[1];
    return vectorAtan2Angle(x,y);
}

int32_t driverCommandRoadAt(const DriverCommand* command,int32_t index,CarRecoverySelection* road)
{
    *road=CarRecoverySelection{NULL,NULL};
    if(index<0||command->count<=index)return 0;
    const CarRecoverySelection* authored=&command->points[index].road;
    if(!authored->group||!authored->pose)return 0;
    *road=*authored;
    return 1;
}

int32_t driverCommandClosestPoint(DriverCommand* command,const VehicleState* vehicle,int32_t nowTicks)
{
    if(nowTicks==command->closestTicks)return command->closestPoint;
    if(command->count<=0){command->closestPoint=0;command->closestTicks=0;return 0;}
    const float threshold=vehicle->forwardSpeed>30.0f?0.0f:0.34200000762939453f;
    float velocity[2];
    vectorNormalize2(velocity,vehicle->velocity);
    int32_t selected=command->count-1;
    for(int32_t index=0;index<command->count;++index){
        const float delta[2]={command->points[index].position[0]-vehicle->position[0],
                              command->points[index].position[1]-vehicle->position[1]};
        float direction[2];vectorNormalize2(direction,delta);
        const float first=direction[0]*velocity[0];
        const float second=direction[1]*velocity[1];
        if(threshold<first+second){
            const float xx=delta[0]*delta[0];
            const float yy=delta[1]*delta[1];
            const float minimumSquaredDistance=16.0f;
            if(minimumSquaredDistance<xx+yy){selected=index;break;}
        }
    }
    command->closestPoint=selected;
    command->closestTicks=nowTicks;
    return selected;
}

int32_t driverCommandPointAtDistance(DriverCommand* command,const VehicleState* vehicle,
                                     int32_t nowTicks,float distance,float output[4])
{
    if(command->count==0)return -1;
    if(command->count==1){
        float delta[4];
        for(int axis=0;axis<4;++axis)delta[axis]=command->points[0].position[axis]-vehicle->position[axis];
        vectorSetLength3(delta,delta,distance);
        for(int axis=0;axis<4;++axis)output[axis]=vehicle->position[axis]+delta[axis];
        return 0;
    }
    int32_t index=driverCommandClosestPoint(command,vehicle,nowTicks);
    const int32_t first=index;
    float cumulative[DRIVER_COMMAND_CAPACITY];
    cumulative[index]=driverCommandDistanceThree(command->points[index].position,vehicle->position);
    if(cumulative[index]<distance){
        ++index;
        while(index<command->count){
            cumulative[index]=driverCommandDistanceThree(command->points[index-1].position,command->points[index].position)+cumulative[index-1];
            if(distance<=cumulative[index])break;
            ++index;
        }
    }
    const int32_t last=command->count-1;
    if(index>last){
        float delta[4];
        for(int axis=0;axis<4;++axis)delta[axis]=command->points[last].position[axis]-command->points[last-1].position[axis];
        vectorSetLength3(delta,delta,distance-cumulative[last]);
        for(int axis=0;axis<4;++axis)output[axis]=command->points[last].position[axis]+delta[axis];
        return last;
    }
    const float* origin;
    float previous;
    int32_t segment;
    if(first<index){segment=index-1;previous=cumulative[segment];origin=command->points[segment].position;}
    else{segment=-1;previous=0.0f;origin=vehicle->position;}
    const float fraction=finiteRatio(distance-previous,cumulative[index]-previous);
    for(int axis=0;axis<4;++axis){
        const float delta=command->points[index].position[axis]-origin[axis];
        const float scaled=delta*fraction;
        output[axis]=scaled+origin[axis];
    }
    return segment;
}

int32_t driverCommandImportedTrafficPointAtDistance(DriverCommand* command,const VehicleState* vehicle,
                                     int32_t nowTicks,float distance,float output[4])
{
    if(command->count>=2){
        // PC closest_sample measures all three coordinates and tests the
        // interiors of ordered segments independently of vehicle velocity.
        // Use that metric on the actual native actuator polyline.
        double nearest=std::numeric_limits<double>::infinity();
        int32_t selected=0;float origin[4];
        for(int32_t index=0;index<command->count;++index){
            double squaredDistance=0;
            for(int axis=0;axis<3;++axis){const double delta=static_cast<double>(command->points[index].position[axis])-vehicle->position[axis];squaredDistance+=delta*delta;}
            if(squaredDistance<nearest){nearest=squaredDistance;selected=index;memcpy(origin,command->points[index].position,sizeof(origin));}
        }
        for(int32_t index=1;index<command->count;++index){
            const float* first=command->points[index-1].position;const float* last=command->points[index].position;
            double denominator=0,numerator=0;
            for(int axis=0;axis<3;++axis){const double segment=static_cast<double>(last[axis])-first[axis];denominator+=segment*segment;numerator+=(static_cast<double>(vehicle->position[axis])-first[axis])*segment;}
            if(!(0.0<numerator && numerator<denominator))continue;
            const double fraction=numerator/denominator;float projected[4];double squaredDistance=0;
            for(int axis=0;axis<3;++axis){const double point=first[axis]+fraction*(static_cast<double>(last[axis])-first[axis]);projected[axis]=static_cast<float>(point);const double delta=point-vehicle->position[axis];squaredDistance+=delta*delta;}projected[3]=1;
            if(squaredDistance<nearest){nearest=squaredDistance;selected=index;memcpy(origin,projected,sizeof(origin));}
        }
        // Source lookahead excludes lateral distance from the car to its
        // path. Borrow a local projected origin; never relocate the real car
        // or replace the remaining bends with a car-to-future-knot chord.
        VehicleState projected=*vehicle;projected.position=origin;
        command->closestPoint=selected;command->closestTicks=nowTicks;
        float available=driverCommandDistanceThree(command->points[selected].position,origin);
        for(int32_t index=selected+1;index<command->count;++index)
            available+=driverCommandDistanceThree(command->points[index-1].position,command->points[index].position);
        if(distance>=available){
            // A dense source road can span several native20 command windows.
            // The next ordinary replan follows its retained road/pose owner.
            // Until then, do not extrapolate beyond this window across bends
            // which have not been published to the actuator yet.
            memcpy(output,command->points[command->count-1].position,sizeof(float)*4);
            return command->count-1;
        }
        return driverCommandPointAtDistance(command,&projected,nowTicks,distance,output);
    }
    if(command->count==1){memcpy(output,command->points[0].position,sizeof(float)*4);return 0;}
    return driverCommandPointAtDistance(command,vehicle,nowTicks,distance,output);
}

float driverCommandSegmentTime(float distance,float firstSpeed,float secondSpeed)
{
    if(fabsf(firstSpeed)<=0.0010000000474974513f&&fabsf(secondSpeed)<=0.0010000000474974513f)
        return 9999999.0f;
    const float mean=(firstSpeed+secondSpeed)*0.5f;
    return finiteRatio(distance,mean);
}

static int32_t driverCommandOwnedClosestPoint(DriverCommand* command,const DriverPhysicsVehicle* context)
{
    const auto* movement=context->movement;const int32_t now=movement->bindings.environment->clock->worldTimer;
    const auto* driver=movement->bindings.owner ? movement->bindings.owner->Driver():nullptr;
    if(movement->bindings.route && (movement->bindings.route->sourceRoadFlags&2u) &&
       (!movement->bindings.route->nativePreparedPaths ||
        (movement->bindings.route->nativePreparedInputVersion>=52u && driver && driver->kind==CAR_DRIVER_AI)) && command->count>=2){
        float point[4];driverCommandImportedTrafficPointAtDistance(command,movement->bindings.state,now,0,point);
        return command->closestPoint;
    }
    return driverCommandClosestPoint(command,movement->bindings.state,now);
}

void driverCommandAdvance(DriverCommand* command,const VehicleState* vehicle,
                           int32_t nowTicks,float distance)
{
    if(command->count==0)command->length=0.0f;
    else if(fabsf(distance)<=0.0010000000474974513f||distance<0.0f){
        command->count=0;
        command->length=0.0f;
    }else{
        int32_t first=0;
        while(first<command->count){
            const float x=command->points[first].position[0]-vehicle->position[0];
            const float y=command->points[first].position[1]-vehicle->position[1];
            const float firstProjection=vehicle->velocity[0]*x;
            const float secondProjection=vehicle->velocity[1]*y;
            if(0.0f<firstProjection+secondProjection)break;
            ++first;
        }
        if(first>=command->count){command->count=0;command->length=0.0f;}
        else{
            if(first>0)driverCommandTrimFront(command,first,0);
            float point[4];
            const int32_t segment=driverCommandPointAtDistance(command,vehicle,nowTicks,distance,point);
            if(segment<command->count-1){
                int32_t previous;
                if(segment>=0){previous=segment;command->count=segment+1;}
                else{previous=driverCommandClosestPoint(command,vehicle,nowTicks);command->count=0;}
                const CarRecoverySelection road=command->points[previous].road;
                const int32_t lane=command->points[previous].laneIndex;
                driverCommandAppend(command,point,&road,lane,0,NULL);
                driverCommandRecalculateLength(command);
            }
        }
    }
    command->adjustmentTicks=0;
    command->lastSpeedPoint=-1;
    command->closestTicks=0;
}



void driverCommandBuildVelocityPath(DriverCommand* command,const DriverPhysicsVehicle* context)
{
    const CarMovement* movement=context->movement;
    const VehicleState* vehicle=movement->bindings.state;
    driverCommandAdvance(command,NULL,movement->bindings.environment->clock->worldTimer,0.0f);
    const float maximumDistance=driverPlanningDistance(context);
    float position[2]={vehicle->position[0],vehicle->position[1]};
    float velocity[2]={vehicle->velocity[0],vehicle->velocity[1]};
    const float* acceleration=vehicle->linearAcceleration;
    const float aa=acceleration[0]*acceleration[0];
    const float ab=acceleration[1]*acceleration[1];
    const float accelerationLength=sqrtf(aa+ab);
    const float vv=velocity[0]*velocity[0];
    const float vw=velocity[1]*velocity[1];
    if(sqrtf(vv+vw)*0.75f<accelerationLength){driverCommandBuildStraight(command,context);return;}
    float distance=0.0f;
    while(distance<maximumDistance&&command->count<DRIVER_COMMAND_CAPACITY){
        float nextVelocity[2],nextPosition[4]={0.0f,0.0f,0.0f,0.0f};
        vectorMultiplyAdd2(nextVelocity,velocity,acceleration,0.1f);
        vectorMultiplyAdd2(nextPosition,position,nextVelocity,0.1f);
        driverCommandAppend(command,nextPosition,NULL,-1,1,NULL);
        const float x=position[0]-nextPosition[0];
        const float y=position[1]-nextPosition[1];
        const float xx=x*x;
        const float yy=y*y;
        distance=distance+sqrtf(xx+yy);
        const float first=nextVelocity[0]*vehicle->velocity[0];
        const float second=nextVelocity[1]*vehicle->velocity[1];
        position[0]=nextPosition[0];position[1]=nextPosition[1];
        velocity[0]=nextVelocity[0];velocity[1]=nextVelocity[1];
        if(first+second<0.0f)break;
    }
}

void driverCommandBlendPredictedPath(DriverCommand* command,const DriverPhysicsVehicle* context)
{
    const CarMovement* movement=context->movement;
    const int32_t nowTicks=movement->bindings.environment->clock->worldTimer;
    if(command->adjustmentTicks==nowTicks||movement->bindings.player)return;
    command->adjustmentTicks=nowTicks;
    const VehicleState* vehicle=movement->bindings.state;
    float position[2]={vehicle->position[0],vehicle->position[1]};
    float velocity[2]={vehicle->velocity[0],vehicle->velocity[1]};
    const float* acceleration=vehicle->linearAcceleration;
    const float speed=vehicle->speed;
    float totalTime=0.0f;
    int32_t index=driverCommandOwnedClosestPoint(command,context);
    if(speed<1.0f||index>=command->count)return;
    do{
        const float* previous=index==command->closestPoint?vehicle->position:command->points[index-1].position;
        const float x=previous[0]-command->points[index].position[0];
        const float y=previous[1]-command->points[index].position[1];
        const float xx=x*x;
        const float yy=y*y;
        const float duration=finiteRatio(sqrtf(xx+yy),speed);
        totalTime=totalTime+duration;
        float nextVelocity[2],predicted[2];
        vectorMultiplyAdd2(nextVelocity,velocity,acceleration,duration);
        vectorMultiplyAdd2(predicted,position,nextVelocity,duration);
        float weight=totalTime*1.3333333730697632f;
        if(1.0f<weight)weight=1.0f;
        const float predictedWeight=1.0f-weight;
        const float originalX=command->points[index].position[0]*weight;
        const float originalY=command->points[index].position[1]*weight;
        const float predictedX=predicted[0]*predictedWeight;
        const float predictedY=predicted[1]*predictedWeight;
        const bool sourcePath=movement->bindings.route && (movement->bindings.route->sourceRoadFlags&2u);
        // The native forecast is planar. Retain authored height in an
        // imported copied command so the shared3D finite-segment selector
        // does not mistake this planar calculation for a drop to worldZ0.
        const float changed[4]={originalX+predictedX,originalY+predictedY,
            sourcePath?command->points[index].position[2]:0.0f,
            sourcePath?command->points[index].position[3]:0.0f};
        const CarRecoverySelection road=command->points[index].road;
        const int32_t lane=command->points[index].laneIndex;
        velocity[0]=nextVelocity[0];velocity[1]=nextVelocity[1];
        position[0]=predicted[0];position[1]=predicted[1];
        driverCommandSetPoint(command,index,changed,&road,lane,0.0f);
        ++index;
    }while(totalTime<0.75f&&index<command->count);
}

int32_t driverCommandCheckLateralAcceleration(const DriverCommand* command,const DriverPhysicsVehicle* vehicle,
    const float initialVelocity[2],const float finalVelocity[2],float* finalSpeed,float distance,float initialSpeed)
{
    const float x=finalVelocity[0]-initialVelocity[0];
    const float y=finalVelocity[1]-initialVelocity[1];
    const float time=driverCommandSegmentTime(distance,initialSpeed,*finalSpeed);
    if(fabsf(time)<=0.0010000000474974513f){*finalSpeed=initialSpeed;return 1;}
    const float inverseTime=finiteRatio(1.0f,time);
    const float changeX=x*inverseTime;
    const float changeY=y*inverseTime;
    const float xx=initialVelocity[0]*initialVelocity[0];
    const float yy=initialVelocity[1]*initialVelocity[1];
    const float dotX=initialVelocity[0]*changeX;
    const float dotY=initialVelocity[1]*changeY;
    const float along=finiteRatio(dotX+dotY,xx+yy);
    const float alongX=initialVelocity[0]*along;
    const float alongY=initialVelocity[1]*along;
    const float lateralX=changeX-alongX;
    const float lateralY=changeY-alongY;
    const float lateralXX=lateralX*lateralX;
    const float lateralYY=lateralY*lateralY;
    const float lateral=sqrtf(lateralXX+lateralYY);
    const float alongXX=alongX*alongX;
    const float alongYY=alongY*alongY;
    const float limit=driverCommandLateralAccelerationLimit(command,vehicle,sqrtf(alongXX+alongYY));
    return lateral<limit||fabsf(lateral-limit)<=0.0010000000474974513f;
}

int32_t driverCommandCheckStartingTurn(const DriverCommand* command,const DriverPhysicsVehicle* context,
    const float point[2],float* targetSpeed,float lookaheadSeconds)
{
    const VehicleState* vehicle=context->movement->bindings.state;
    const float distance=lookaheadSeconds*fabsf(vehicle->forwardSpeed);
    float direction[2]={point[0]-vehicle->position[0],point[1]-vehicle->position[1]};
    vectorSetLength2(direction,direction,*targetSpeed);
    return driverCommandCheckLateralAcceleration(command,context,vehicle->velocity,direction,targetSpeed,distance,vehicle->speed);
}

int32_t driverCommandCheckTurn(const DriverCommand* command,const DriverPhysicsVehicle* context,
    const float first[2],const float current[2],const float next[2],float* targetSpeed,float distance,float initialSpeed)
{
    if(fabsf(initialSpeed)<=0.0010000000474974513f)return 1;
    if(fabsf(distance)<=0.0010000000474974513f){*targetSpeed=initialSpeed;return 1;}
    const float firstDelta[2]={current[0]-first[0],current[1]-first[1]};
    float initialVelocity[2];vectorSetLength2(initialVelocity,firstDelta,initialSpeed);
    float finalVelocity[2]={next[0]-current[0],next[1]-current[1]};
    vectorSetLength2(finalVelocity,finalVelocity,*targetSpeed);
    return driverCommandCheckLateralAcceleration(command,context,initialVelocity,finalVelocity,targetSpeed,distance,initialSpeed);
}

float driverCommandPlanSpeed(DriverCommand* command,const DriverPhysicsVehicle* context)
{
    if(command->count==0)return -1.0f;
    const CarMovement* movement=context->movement;
    const VehicleState* vehicle=movement->bindings.state;
    float distances[DRIVER_COMMAND_CAPACITY];
    int32_t accepted=1;
    int32_t finished=command->count==1;
    if(finished){
        command->points[0].targetSpeed=vehicle->speed;
        distances[0]=driverCommandDistanceTwo(vehicle->position,command->points[0].position);
    }
    const int32_t first=driverCommandOwnedClosestPoint(command,context);
    if(first>=command->count)return -1.0f;
    if(!finished){
        for(int32_t index=first;index<command->count;++index){
            command->points[index].targetSpeed=vehicle->speed;
            const float* previous=index==first?vehicle->position:command->points[index-1].position;
            distances[index]=driverCommandDistanceTwo(command->points[index].position,previous);
        }
        int32_t index=first;
        float time=driverCommandSegmentTime(distances[first],vehicle->speed,command->points[first].targetSpeed);
        if(time<0.4000000059604645f){
            while(index<command->count){
                ++index;
                if(index>=command->count)break;
                const float distance=driverCommandDistanceTwo(vehicle->position,command->points[index].position);
                time=driverCommandSegmentTime(distance,vehicle->speed,command->points[index].targetSpeed);
                if(!(time<0.4000000059604645f))break;
            }
        }
        if(index+1<command->count)
            accepted=driverCommandCheckStartingTurn(command,context,command->points[index].position,
                                                     &command->points[index].targetSpeed,0.5f);
        if(!accepted)finished=1;
        ++index;
        const int32_t last=driverCommandLastSegment(command);
        while(!finished&&index<=last){
            const int32_t previous=index-1;
            float distance=driverCommandDistanceTwo(command->points[previous].position,command->points[index].position);
            time=driverCommandSegmentTime(distance,command->points[previous].targetSpeed,command->points[index].targetSpeed);
            if(time<0.4000000059604645f&&index<command->count){
                do{
                    ++index;
                    if(index>=command->count)break;
                    distance=driverCommandDistanceTwo(command->points[previous].position,command->points[index].position);
                    time=driverCommandSegmentTime(distance,command->points[previous].targetSpeed,command->points[index].targetSpeed);
                }while(time<0.4000000059604645f&&index<command->count);
            }
            if(index<=last){
                accepted=driverCommandCheckTurn(command,context,command->points[previous].position,
                    command->points[index].position,command->points[index+1].position,&command->points[index].targetSpeed,
                    distance,command->points[previous].targetSpeed);
                ++index;
            }else finished=1;
            if(!accepted)finished=1;
        }
    }
    if(!accepted)return -1.0f;
    float totalDistance=distances[first];
    const float halfDistance=distances[first]*0.5f;
    float weighted=halfDistance*(command->points[first].targetSpeed+vehicle->speed);
    for(int32_t index=first+1;index<command->count;++index){
        const float half=distances[index]*0.5f;
        totalDistance=totalDistance+distances[index];
        const float speed=command->points[index].targetSpeed+command->points[index-1].targetSpeed;
        weighted=weighted+half*speed;
    }
    return 0.0f<totalDistance?finiteRatio(weighted,totalDistance):-1.0f;
}

float driverCommandSourceFeasibleSpeed(const DriverCommand* command,
    const DriverPhysicsVehicle* context,float requested)
{
    if(!(requested>0) || command->count<2 || command->lastSpeedPoint>=0)return requested;
    const auto& actual=*context->movement->bindings.state;
    DriverCommand plan=*command;float origin[4];
    driverCommandImportedTrafficPointAtDistance(&plan,&actual,context->movement->bindings.environment->clock->worldTimer,0,origin);
    const int first=plan.closestPoint;float distance=0,allowed=requested;
    for(int index=first;index<=driverCommandLastSegment(&plan);++index){
        distance+=driverCommandDistanceTwo(index==first?origin:plan.points[index-1].position,plan.points[index].position);
        int previous=index-1,next=index+1;
        while(previous>=0 && driverCommandDistanceTwo(plan.points[previous].position,plan.points[index].position)==0)--previous;
        // Decision clones retain their individual metadata. Borrow distinct
        // geometry for the speed query so a zero-length clone cannot hide
        // the real bend; no command or marker is removed.
        if(previous<0 || next>=plan.count || driverCommandDistanceTwo(plan.points[index].position,plan.points[next].position)==0)continue;
        const float segment=driverCommandDistanceTwo(plan.points[previous].position,plan.points[index].position);
        const auto feasible=[&](float speed){float finalSpeed=speed;
            return driverCommandCheckTurn(&plan,context,plan.points[previous].position,plan.points[index].position,
                plan.points[next].position,&finalSpeed,segment,speed)!=0;};
        if(feasible(requested))continue;
        float low=0,high=requested;
        for(unsigned bit=0;bit<24;++bit){const float middle=low+(high-low)*.5f;
            if(middle==low || middle==high)break;
            if(feasible(middle))low=middle;else high=middle;
        }
        hp2::Require(feasible(low),"Imported corner speed inverse lost its accepted native turn endpoint");
        // The native braking estimator is monotone in speed. Evaluating it
        // at the slower corner gives a conservative reachable-speed envelope
        // from v_now^2 = v_corner^2 - 2*a*remainingArc, without slowing to a
        // distant corner's speed immediately. No gain or new tyre law.
        const float acceleration=driverBrakingAcceleration(context,low);
        const double square=static_cast<double>(low)*low-2.0*acceleration*distance;
        if(square>=0 && std::isfinite(square))allowed=std::min(allowed,static_cast<float>(std::sqrt(square)));
    }
    return allowed;
}

// The native resource stores a speed at each lane/road sample. PC AIP speed
// preferences alone are not that baked driving-line input. Prepare the missing
// input once for the actual car, instead of replacing its live controller or
// repeatedly inverting every newly published command.
struct DriverPreparedRoadSpeeds {
    struct Node {const CarRecoveryGroup* group;const CarRecoveryPose* pose;};
    DriverPhysicsVehicle vehicle;
    const CarRecoveryPointRegistry* registry;
    std::array<size_t,255> groupFirst;
    std::vector<Node> nodes;
    std::array<std::vector<float>,21> lanes;

    explicit DriverPreparedRoadSpeeds(const DriverPhysicsVehicle& input)
        :vehicle(input),registry(input.movement->bindings.recoveryPoints)
    {groupFirst.fill(SIZE_MAX);}

    float braking(float speed) const
    {
        // The same road input is consumed by the physical driver and Belt.
        // Its approach envelope cannot assume more braking than Belt's
        // original -20m/s2 world-acceleration limit can actually deliver.
        return std::max(driverBrakingAcceleration(&vehicle,speed),-20.0f);
    }

    void prepareNodes()
    {
        if(!nodes.empty())return;
        size_t count=0;
        for(size_t i=0;i<registry->groupCount;++i)
            if(registry->groups[i].category==0)count+=registry->groups[i].poseCount;
        nodes.reserve(count);
        for(size_t i=0;i<registry->groupCount;++i){const auto& group=registry->groups[i];
            if(group.category!=0)continue;
            hp2::Require(group.id>=0 && group.id<255 && group.poseCount>0,
                "Prepared road speed input has an invalid native group");
            groupFirst[group.id]=nodes.size();
            for(int p=0;p<group.poseCount;++p)nodes.push_back({&group,&group.poses[p]});
        }
    }
    size_t index(const CarRecoveryGroup* group,const CarRecoveryPose* pose) const
    {
        if(!group || group->id<0 || group->id>=255 || groupFirst[group->id]==SIZE_MAX)return SIZE_MAX;
        const int p=carRecoveryOwnedPoseIndex(group,pose);
        if(p<0)return SIZE_MAX;
        const size_t at=groupFirst[group->id]+static_cast<size_t>(p);
        return at<nodes.size() && nodes[at].group==group && nodes[at].pose==pose?at:SIZE_MAX;
    }
    size_t adjacent(size_t at,bool forward) const
    {
        const auto& node=nodes[at];
        if(const auto* pose=carRecoveryAdjacentPose(node.group,node.pose,forward?1:0))
            return index(node.group,pose);
        // At a native group end the mandatory connection owns continuation.
        // Optional choices retain their own native decision/command owner.
        // Coincident decision records are not extra road distance.
        const int begin=forward?node.group->poseCount-1:0;
        for(int p=begin;p>=0 && p<node.group->poseCount;p+=forward?-1:1){
            const auto* pose=&node.group->poses[p];
            if(p!=begin && driverCommandDistanceTwo(pose->position,node.pose->position)>0)break;
            const auto* link=carRecoveryPointConnection(registry,pose);
            if(!link || (link->flags&7u)!=2u || !!(link->flags&8u)==forward)continue;
            const auto* group=carRecoveryConnectionGroup(registry,link);
            const auto* next=carRecoveryConnectionPose(registry,link);
            return index(group,next);
        }
        return SIZE_MAX;
    }
    void prepareLane(int lane)
    {
        auto& stored=lanes[lane];if(!stored.empty())return;
        prepareNodes();const size_t count=nodes.size();
        std::vector<float> limits(count,std::numeric_limits<float>::infinity());
        std::vector<std::array<float,4>> points(count);
        std::vector<size_t> next(count),previous(count),heads(count,SIZE_MAX),links(count,SIZE_MAX);
        const bool forward=lane<10 || lane==20;
        for(size_t i=0;i<count;++i){
            driverRoadPointPosition(nodes[i].pose,points[i].data(),0,
                static_cast<float>(nodes[i].pose->laneOffsetsQuantized[lane])/256.0f);
            next[i]=adjacent(i,forward);previous[i]=adjacent(i,!forward);
            if(next[i]!=SIZE_MAX){links[i]=heads[next[i]];heads[next[i]]=i;}
        }
        DriverCommand nativeQuery{};
        using Pending=std::pair<float,size_t>;
        std::priority_queue<Pending,std::vector<Pending>,std::greater<Pending>> pending;
        for(size_t i=0;i<count;++i){
            size_t following=next[i];
            for(int k=0;following!=SIZE_MAX && k<DRIVER_COMMAND_CAPACITY &&
                driverCommandDistanceTwo(points[i].data(),points[following].data())==0;++k)
                following=next[following];
            if(following==SIZE_MAX || following==i)continue;
            const auto feasible=[&](float speed){
                size_t before=previous[i];float distance=0;
                for(int k=0;before!=SIZE_MAX && before!=i && k<DRIVER_COMMAND_CAPACITY;++k){
                    distance=driverCommandDistanceTwo(points[before].data(),points[i].data());
                    // CalculateMaxSpeed/PlanSpeed combine nearby nodes until
                    // their native travel time reaches 0.4 seconds. Density
                    // subdivisions must not become independent sharp turns.
                    if(driverCommandSegmentTime(distance,speed,speed)>=0.4000000059604645f ||
                        previous[before]==SIZE_MAX || k+1==DRIVER_COMMAND_CAPACITY)break;
                    before=previous[before];
                }
                if(before==SIZE_MAX || before==i || !(distance>0))return true;
                float finalSpeed=speed;
                return driverCommandCheckTurn(&nativeQuery,&vehicle,points[before].data(),points[i].data(),
                    points[following].data(),&finalSpeed,distance,speed)!=0;
            };
            // 255 is the original unsigned-byte lane-speed domain, not a
            // new desired speed. An unconstrained line remains unbounded;
            // actual source speed, car performance and native pace still win.
            if(feasible(255.0f))continue;
            float low=0,high=255.0f;
            for(unsigned bit=0;bit<24;++bit){const float middle=low+(high-low)*.5f;
                if(middle==low || middle==high)break;
                if(feasible(middle))low=middle;else high=middle;
            }
            hp2::Require(feasible(low),"Prepared native lane speed lost its accepted turn endpoint");
            limits[i]=low;pending.push({low,i});
        }
        // Propagate only a real upcoming corner's braking envelope along
        // native mandatory links. Labels grow with distance, so the shortest
        // constrained approach wins even on closed circuits. No lap counter,
        // random choice, live target or command is retained in this cache.
        while(!pending.empty()){
            const auto [speed,at]=pending.top();pending.pop();if(speed!=limits[at])continue;
            const float acceleration=braking(speed);
            hp2::Require(std::isfinite(acceleration) && acceleration<0,
                "Prepared road speed input lost its actual native brake model");
            for(size_t before=heads[at];before!=SIZE_MAX;before=links[before]){
                const float distance=driverCommandDistanceTwo(points[before].data(),points[at].data());
                const double square=static_cast<double>(speed)*speed-2.0*acceleration*distance;
                const float allowed=static_cast<float>(std::sqrt(square));
                if(allowed<limits[before]){limits[before]=allowed;pending.push({allowed,before});}
            }
        }
        stored.swap(limits);
    }
};

DriverPreparedRoadSpeeds* driverPreparedRoadSpeedsCreate(const DriverPhysicsVehicle* vehicle)
{
    if(!vehicle || !vehicle->movement || !vehicle->tuning || !vehicle->movement->bindings.route ||
       !vehicle->movement->bindings.route->nativePreparedPaths ||
       !vehicle->movement->bindings.recoveryPoints || !vehicle->movement->bindings.recoveryPoints->groups)return nullptr;
    return new(std::nothrow) DriverPreparedRoadSpeeds(*vehicle);
}

void driverPreparedRoadSpeedsDispose(DriverPreparedRoadSpeeds* speeds){delete speeds;}

float driverPreparedRoadSpeed(DriverPreparedRoadSpeeds* speeds,const CarRecoveryGroup* group,
    const CarRecoveryPose* pose,int32_t lane,float requested)
{
    if(!speeds || !(requested>0) || lane<0 || lane>=21 || !group || group->category!=0)return requested;
    hp2::Require(speeds->registry==speeds->vehicle.movement->bindings.recoveryPoints,
        "Prepared lane speeds crossed a track/model lifetime");
    speeds->prepareLane(lane);const size_t index=speeds->index(group,pose);
    if(index==SIZE_MAX)return requested;
    const float limit=speeds->lanes[lane][index];if(!std::isfinite(limit))return requested;
    const auto* position=speeds->vehicle.movement->bindings.state->position;
    float distance=(pose->position[0]-position[0])*pose->direction[0]+
        (pose->position[1]-position[1])*pose->direction[1];
    if(lane>=10 && lane!=20)distance=-distance;
    if(distance>0){const float acceleration=speeds->braking(limit);
        return std::min(requested,static_cast<float>(std::sqrt(static_cast<double>(limit)*limit-2.0*acceleration*distance)));}
    return std::min(requested,limit);
}
