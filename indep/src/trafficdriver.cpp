#include "indep/inc/TrafficDriver.hpp"
#include "indep/inc/AITickSchedule.hpp"
#include "indep/inc/AIPlan.hpp"
#include "indep/inc/AIPlan.hpp"
#include "indep/inc/AICarController.hpp"
#include "indep/inc/AICarController.hpp"
#include "indep/inc/TrackRoute.hpp"
#include "bware/inc/bMath.hpp"
#include <stdlib.h>
#include "indep/inc/AICarController.hpp"
#include "indep/inc/AIPlan.hpp"
#include "indep/inc/AIPlan.hpp"
#include "indep/inc/AIPlan.hpp"
#include "indep/inc/AIPlan.hpp"
#include "indep/inc/AIPlan.hpp"
#include "indep/inc/AICarController.hpp"
#include "indep/inc/World.hpp"
#include "indep/inc/CarDriver.hpp"
#include "indep/inc/CarSounds.hpp"
#include "indep/inc/Player.hpp"
#include "indep/inc/World.hpp"
#include "indep/inc/AICarController.hpp"
#include "indep/inc/AICarController.hpp"
#include <string.h>
#include "indep/inc/DrivingChoice.hpp"
#include "indep/inc/Pursuit.hpp"
#include "indep/inc/Replay.hpp"
#include "indep/inc/Track.hpp"
#include <algorithm>
#include <cmath>

namespace {
constexpr float sourceTrafficSpeed=35.0f*.44703f; // AIRacers.ini/TRF0, ai_profile_ini.
constexpr float sourceSlowSpeed=4.470300197601318359375f;
constexpr float sourceYieldSpeed=6.7054500579833984375f; // float_word(1087804172).
constexpr float sourceControlStep=1.0f/30.0f; // step_systems full_step on odd 60Hz ticks.
bool trafficSource33(const TrafficDriver* driver)
{
    const auto* route=driver->base.physics.movement->bindings.route;
    return route && route->nativePreparedInputVersion>=33u;
}
const float* trafficSourceOwnEdge(const TrafficDriver* driver,const DriverSourceRoadSample& sample)
{
    const auto* route=driver->source.path.route;const bool positive=driver->source.path.current.direction>0;
    // The sampler preserves PC vector12/15 identities for all consumers.
    // Traffic33 maps their drive side to native own-right in BOTH physical
    // frames; reflecting geometry must not restore left-side traffic.
    const bool edge15=trafficSource33(driver)?positive==(route->sourceReflectLegacyY!=0):positive;
    return edge15?sample.boundary15:sample.boundary12;
}

void trafficSourceBodyPoint(const VehicleState* state,const float point[3],float local[3])
{
    const float delta[3]={point[0]-state->position[0],point[1]-state->position[1],point[2]-state->position[2]};
    for(int axis=0;axis<3;++axis)local[axis]=state->orientation[axis*4]*delta[0]+
        state->orientation[axis*4+1]*delta[1]+state->orientation[axis*4+2]*delta[2];
}

void trafficSourcePublishRoad(TrafficDriver* driver)
{
    const auto& frame=driver->source.path.current;
    const auto* registry=driver->base.physics.movement->bindings.recoveryPoints;
    for(size_t i=0;i<registry->groupCount;++i) {
        const auto& group=registry->groups[i];
        if(group.category==0 && group.id==frame.section) {
            const auto* anchor=carRecoverySourceAnchor(registry,frame.section,frame.node);
            if(!anchor)break;
            auto* road=driver->base.currentRoad;
            if(trafficDriverSourceNavigation58(driver)) {
                // Refresh geometry through the existing borrowed owner. A
                // source sample update is not a new native lane selection.
                if(road->group==&group && carRecoveryOwnedPoseIndex(&group,road->recovery.recoveryPose)>=0)
                    road->recovery.recoveryPose=anchor;
                else {
                    driver->base.previousGroupId=road->group?road->group->id:-1;
                    const int lane=driverAILaneForClass(1,driver->base.physics.routeVehicleClass);
                    driverAIRoadAssign(road,&group,anchor,lane,0,
                        driver->base.physics.movement->bindings.environment->clock->worldTimer);
                }
            } else driverAIRoadAssign(road,&group,anchor,0,0,
                    driver->base.physics.movement->bindings.environment->clock->worldTimer);
            return;
        }
    }
    driver->result=CAR_DRIVER_MISSING_ROAD;
}
float trafficSourceLateral(const TrafficDriver* driver,const DriverSourceRoadSample& sample)
{
    const auto* point=driver->base.physics.movement->bindings.state->position;
    float numerator=0,denominator=0;
    for(int k=0;k<2;++k) {
        const float across=sample.boundary12[k]-sample.boundary15[k];
        numerator+=(point[k]-sample.boundary15[k])*across;denominator+=across*across;
    }
    if(!(denominator>0))return 0;
    const float value=2.0f*std::clamp(numerator/denominator,0.0f,1.0f)-1.0f;
    const float directed=driver->source.path.current.direction>0?-value:value;
    return trafficSource33(driver) && !driver->source.path.route->sourceReflectLegacyY?-directed:directed;
}
bool trafficSourceYields(const TrafficDriver* driver)
{
    const auto* simulation=driver->base.environment->simulation;
    const auto* manager=simulation->pursuit;
    if(!manager)return false;
    const auto& own=driver->source.path;
    const auto* point=driver->base.physics.movement->bindings.state->position;
    for(size_t i=0;i<manager->groupCount;++i) {
        const auto* group=manager->groups[i];
        if(!group || !group->target || group->activeCount<=0)continue;
        const auto* target=group->target->bindings.state;
        const auto* road=group->target->bindings.owner->Driver();
        const auto* current=carDriverCurrentGroup(const_cast<CarDriver*>(road),0);
        if(!current || (current->id!=own.previous.section && current->id!=own.current.section && current->id!=own.next.section))continue;
        const float dx=target->position[0]-point[0],dy=target->position[1]-point[1],dz=target->position[2]-point[2];
        if(dx*dx+dy*dy+dz*dz<2500.0f)return true;
    }
    return false;
}
bool trafficSourceAhead(TrafficDriver* driver)
{
    const auto* simulation=driver->base.environment->simulation;
    auto* movement=driver->base.physics.movement;auto* state=movement->bindings.state;
    float minBounds[4],maxBounds[4];driverCollisionBounds(&driver->base.physics,minBounds,maxBounds);
    const float halfWidth=(maxBounds[1]-minBounds[1])*.5f;
    for(size_t i=0;i<simulation->frameCount;++i) {
        const auto* frame=simulation->frames[i];
        if(!frame || !frame->movement || frame->movement==movement)continue;
        auto* car=frame->movement->bindings.owner;
        if(!car->driverInfo || car->driverInfo->driverClass==3 || !frame->movement->bindings.ownerMotion->actionEnabled)continue;
        const auto* other=frame->movement->bindings.state;const auto* current=carDriverCurrentGroup(car->Driver(),0);
        const auto& path=driver->source.path;
        if(!current || (current->id!=path.previous.section && current->id!=path.current.section && current->id!=path.next.section))continue;
        const float dx=other->position[0]-state->position[0],dy=other->position[1]-state->position[1],dz=other->position[2]-state->position[2];
        if(dx*dx+dy*dy+dz*dz>2500.0f)continue;
        float local[3];trafficSourceBodyPoint(state,other->position,local);
        if(local[0]<30.0f && local[0]>maxBounds[0] && std::fabs(local[1])<2.0f*halfWidth)return true;
    }
    return false;
}
void trafficSourcePedals(TrafficDriver* driver,float requested)
{
    auto& source=driver->source;auto* movement=driver->base.physics.movement;
    auto* output=movement->bindings.controls;const float speed=movement->bindings.state->forwardSpeed;
    source.wantedSpeed=requested;
    if(source.airborneTicks>15){output->throttle=output->brake=0;return;}
    float& pedal=source.pedal;
    if(requested>0 && speed>0) {
        const float error=requested-speed;
        pedal=error<-sourceSlowSpeed?std::clamp(error*2.2369899749755859375f*.02f,-1.0f,1.0f):
            error<0?0:std::clamp(error*2.2369899749755859375f*.05f,-1.0f,1.0f);
    } else {
        if(speed>sourceSlowSpeed && requested<-sourceSlowSpeed && pedal>=0)pedal=-1;
        else if(speed<-sourceSlowSpeed && requested>sourceSlowSpeed && pedal<=0)pedal=1;
        if(speed<requested)pedal=std::min(pedal+.06f,1.0f);
        else if(speed>requested) {
            if(speed<requested+sourceSlowSpeed && speed>26.82180023193359375f)pedal=0;
            else pedal=std::min(pedal,0.0f)-.06f;
        } else if(pedal<0)pedal=0;
        else if(pedal>0)pedal=std::max(pedal-.06f,0.0f);
        pedal=std::clamp(pedal,-1.0f,1.0f);
        const float error=std::fabs(speed-requested);
        if(error<sourceSlowSpeed) {
            const float ratio=error/sourceSlowSpeed;
            pedal=std::clamp(pedal,-ratio,ratio)*.8f+pedal*.2f;
        }
    }
    // PC byte controls truncate; native pedals are their exact normalized values.
    const float amount=static_cast<float>(static_cast<int32_t>(std::fabs(pedal)*255.0f))/255.0f;
    output->throttle=pedal>=0?amount:0;output->brake=pedal<0?amount:0;output->handbrake=0;
    output->gearRequest=requested<0?0:-1;output->proportionalThrottle=0;
    if(trafficSource33(driver) && movement->bindings.route->nativePreparedInputVersion<34u &&
        requested>0 && movement->bindings.state->gear==0)
        output->gearRequest=1; // Preserve the recorded native33 bridge.
    // Native automatic is -1: mellovatorPrepareStep then selects forward
    // gear2 even when the body currently uses reverse0. Gear1 is neutral,
    // not a request handled by that actuator; retaining it after recovery
    // leaves a positive PC speed intent driving the reverse transmission.
    // Keep the rejected native33 command only for its recorded policy.
    // PC's negative automatic pedal powers reverse after reverse is selected.
    // Native Mellovator has separate throttle/brake and an actual gear owner;
    // braking alone supplies no driven torque (mellovatorDerivativesForStep).
    if(requested<0 && pedal<0 && movement->bindings.state->gear==0) {
        output->throttle=amount;output->brake=0;
    }
}
void trafficSourceSteer(TrafficDriver* driver,const float target[3],int32_t fullSteer=0)
{
    auto& source=driver->source;auto* movement=driver->base.physics.movement;auto* state=movement->bindings.state;
    float local[3];trafficSourceBodyPoint(state,target,local);
    float angle=std::atan2(local[1],local[0]);if(state->forwardSpeed<0)angle=-angle;
    // Explicit physics bridge: source target intent drives the existing native
    // actuator directly. No inferred PC TurningCircleRadius or second PAL PID.
    const float limit=.7853981633974483f*movement->info.steeringRangeDegrees;
    if(source.airborneTicks<=15) {
        if(trafficSource33(driver)) {
            // PC calculate_steering stores turns, clamps to +/-half a turn,
            // then truncates a signed127 command. Its physics car+124 limit
            // is replaced explicitly by this actual native car's actuator
            // range, rather than importing a second physics model or gain.
            const float turns=std::clamp(angle*.15915494309189535f,-.5f,.5f);
            const float nativeLimitTurns=limit*.15915494309189535f;
            const int command=fullSteer?std::clamp(fullSteer,-1,1)*127:
                nativeLimitTurns>0?std::clamp(static_cast<int>(std::clamp(turns,-nativeLimitTurns,nativeLimitTurns)/nativeLimitTurns*127),-127,127):0;
            source.steering=static_cast<float>(command)/127.0f*limit;
        } else source.steering=fullSteer?static_cast<float>(fullSteer)*limit:std::clamp(angle,-limit,limit);
    }
    movement->bindings.controls->steeringAngle=static_cast<uint16_t>(
        static_cast<int32_t>(source.steering*10430.378350470453f));
}
bool trafficSourceRecovery(TrafficDriver* driver,const DriverSourceRoadSample& current,const float forward[3])
{
    const auto& path=driver->source.path;const float direction=static_cast<float>(path.current.direction);
    const float horizontal=std::hypot(current.tangent[0],current.tangent[1]);
    if(!(horizontal>0))return false;
    const float alignment=(forward[0]*current.tangent[0]+forward[1]*current.tangent[1])*direction/horizontal;
    if(alignment>.5f)return false;
    const float hand=trafficSource33(driver)?1.0f:path.route->sourceReflectLegacyY?1.0f:-1.0f;
    const float across=(forward[0]*current.tangent[1]-forward[1]*current.tangent[0])*direction*hand/horizontal;
    const float lateral=trafficSourceLateral(driver,current);int32_t steer=0;float speed=sourceYieldSpeed;
    if(alignment<=-.7070000171661377f) {
        if(lateral<-.25f){steer=-1;speed=-speed;}
        else if(lateral>.25f){steer=1;speed=-speed;}
        else if(lateral>0)steer=1;
        else if(lateral<0)steer=-1;
    }
    if(!steer) {
        if(lateral>.5f && across>=0){steer=1;speed=-speed;}
        else if(lateral<-.5f && across<=0){steer=-1;speed=-speed;}
        else if(across>=0 && lateral<-.5f)steer=-1;
        else if(across<=0 && lateral>.5f)steer=1;
        else if(lateral>-.5f && across<=0){steer=-1;speed=-speed;}
        else if(lateral<.5f && across>=0){steer=1;speed=-speed;}
    }
    if(!steer)return false;
    // Source signed bytes are PCphysical-right positive. Account for the
    // selected world's orientation exactly once at the actuator boundary.
    trafficSourceSteer(driver,driver->source.target,static_cast<int32_t>(hand)*-steer);
    trafficSourcePedals(driver,speed);return true;
}
void trafficSourceTick(TrafficDriver* driver)
{
    auto& source=driver->source;auto* movement=driver->base.physics.movement;auto* state=movement->bindings.state;
    ++source.sourceTicks;
    if(!source.active)return;
    const float forward[3]={state->orientation[0],state->orientation[1],state->orientation[2]};
    source.airborneTicks=vehicleStateGroundedWheelCount(state)?0:source.airborneTicks+1;
    if(!trackSourcePathRefresh(&source.path,state->position,forward,
        trafficSource33(driver)?source.path.current.direction:source.direction)) {
        driver->result=CAR_DRIVER_MISSING_ROAD;return;
    }
    if(!trackSourcePathUpdateSample(&source.path,state->position)) {
        driver->result=CAR_DRIVER_MISSING_ROAD;return;
    }
    if(trafficSource33(driver))source.direction=source.path.current.direction;
    trafficSourcePublishRoad(driver);if(driver->result!=CAR_DRIVER_OK)return;
    DriverSourceRoadSample sample,current;
    // float_word(1091505331), the original minimum traffic lookahead.
    const float minimum=8.94060039520263671875f;
    if(!trackSourcePathTarget(&source.path,state->position,std::max(std::fabs(state->forwardSpeed),minimum),&sample) ||
        !trackSourcePathSample(&source.path,0,&current)){driver->result=CAR_DRIVER_MISSING_ROAD;return;}
    float desired=sourceTrafficSpeed;
    std::copy_n(sample.preferredCenter,3,source.target);
    const bool yielding=trafficSourceYields(driver);
    if(yielding) {
        desired=sourceYieldSpeed;
        if(trafficSource33(driver))std::copy_n(trafficSourceOwnEdge(driver,sample),3,source.target);
        else for(int k=0;k<3;++k)source.target[k]=sample.rawCenter[k]+static_cast<float>(source.path.current.direction)*
            (sample.boundary15[k]-sample.rawCenter[k]);
        if(std::fabs(trafficSourceLateral(driver,current))>.75f)desired=0;
    } else {
        const float alignment=(forward[0]*current.tangent[0]+forward[1]*current.tangent[1]+forward[2]*current.tangent[2])*
            static_cast<float>(source.path.current.direction);
        const bool steerPath=source.airborneTicks<=32 && alignment>=.5f;
        if(!steerPath && trafficSourceRecovery(driver,current,forward))return;
        if(steerPath) {
            const float* edge=trafficSourceOwnEdge(driver,sample);
            for(int k=0;k<3;++k)source.target[k]=(sample.rawCenter[k]+edge[k])*.5f;
            const auto* terrain=movement->bindings.environment->contact.terrain;
            const bool roadMissing=!trafficSource33(driver) &&
                trafficDriverSourceRoadTarget(driver,terrain,&sample,source.path.current.direction,nullptr,source.target)<0;
            DriverSourcePathView view{};trackSourcePathView(&source.path,&view);
            DriverSourceCorridorRequest request{};request.movement=movement;
            request.simulation=driver->base.environment->simulation;request.path=&view;
            std::copy_n(source.target,3,request.wanted);request.wantedSpeed=desired;request.horizon=10;
            request.bestPenalty=3;request.wallsPenalty=-30;request.sidePenalty=-30;
            request.bodyPenalty=-50;request.carPenalty=-10;request.sideRestrictionPenalty=-15;request.nearCarMargin=50;
            request.traffic=1;request.sideEnabled=1;request.spikesEnabled=1;
            DriverSourceCorridorResult result{};
            const int32_t clear=driverLaneSourceCorridor(&request,&result);
            std::copy_n(result.target,3,source.target);desired=result.speed;source.selectedLane=result.selectedLane;
            // The source corridor emits a straight lookahead of at least22m.
            // Resolve its lateral choice at that actual station, rather than
            // letting a changing median turn the other stream into a lane.
            float distance=0;
            for(int k=0;k<3;++k)distance+=(source.target[k]-state->position[k])*current.tangent[k];
            distance*=static_cast<float>(source.path.current.direction);
            DriverSourceRoadSample station{};
            if(!trafficSource33(driver) && distance>=0 && trackSourcePathTarget(&source.path,state->position,distance,&station))
                if(trafficDriverSourceRoadTarget(driver,terrain,&station,source.path.current.direction,source.target,source.target)<0)
                    desired=0;
            if(roadMissing)desired=0;
            // traffic_accept_side_contact always returns true (also for
            // other traffic), so source corridor_apply_car follows at95%.
            if(result.followingCar)desired=result.followingCar->bindings.state->forwardSpeed*.95f;
            if(!clear && trafficSourceAhead(driver))desired=0;
        }
    }
    driver->input.targetPoint[0]=source.target[0];driver->input.targetPoint[1]=source.target[1];
    driver->input.targetSpeed=desired;
    trafficSourceSteer(driver,source.target);trafficSourcePedals(driver,desired);
}
}

int32_t trafficDriverSourceRoadTarget(const TrafficDriver* driver,const TerrainSurface* surface,
    const DriverSourceRoadSample* sample,int32_t direction,const float wanted[3],float target[3])
{
    if(!driver || !sample || !surface || !surface->topology || !surface->topology->importedGroundCount || !target)return 0;
    const float* edge=direction>0?sample->boundary15:sample->boundary12;
    float across[2]{edge[0]-sample->rawCenter[0],edge[1]-sample->rawCenter[1]};
    const float width=std::hypot(across[0],across[1]);if(!(width>0))return 0;
    for(float& value:across)value/=width;
    const float anchor[4]{sample->rawCenter[0],sample->rawCenter[1],sample->rawCenter[2],1};
    const float half[2]{0,width};float span[2]{};
    if(!terrainSurfaceImportedPavedSpan(surface,anchor,across,half,span)) {
        // Most lookaheads stay in the borrowed physical layer and use only
        // indexed immutable source faces. Resolve a layer-changing miss with
        // its own surface; never clone the contact cache on every control.
        hp2::ScopedTerrainSurface query(surface);
        (void)terrainSurfaceElevationInWindow(query.Get(),anchor,nullptr,nullptr,nullptr);
        if(!terrainSurfaceImportedPavedSpan(query.Get(),anchor,across,half,span)) {
            // An authored unpaved road retains its original target. Missing
            // source window/floor is not permission to drive a raw median goal.
            return terrainSurfaceImportedGround(query.Get(),anchor)?0:-1;
        }
    }
    const auto* movement=driver->base.physics.movement;
    const auto* shape=movement->bindings.ownerMotion->collision->shape;
    const float halfWidth=std::max(std::fabs(shape->localMinimum[1]),std::fabs(shape->localMaximum[1]));
    const float middle=(span[0]+span[1])*.5f;
    const float first=std::min(span[0]+halfWidth,middle),last=std::max(span[1]-halfWidth,middle);
    float lateral=middle;
    if(wanted)lateral=std::clamp((wanted[0]-anchor[0])*across[0]+(wanted[1]-anchor[1])*across[1],first,last);
    // Consume wanted before writing target: the controller intentionally uses
    // the same array for an in-place constrained corridor result.
    target[0]=anchor[0]+across[0]*lateral;target[1]=anchor[1]+across[1]*lateral;target[2]=anchor[2];
    return 1;
}

int32_t trafficDriverUsesSource(const TrafficDriver* driver) { return driver && driver->sourcePolicy==1; }
int32_t trafficDriverSourceNavigation58(const TrafficDriver* driver)
{
    const auto* movement=driver?driver->base.physics.movement:nullptr;
    const auto* route=movement?movement->bindings.route:nullptr;
    return trafficDriverUsesSource(driver) && route && (route->sourceRoadFlags&2u) &&
        route->nativePreparedPaths && route->nativePreparedInputVersion>=58u;
}
int32_t trafficDriverSourceRefreshRoad(TrafficDriver* driver)
{
    if(!trafficDriverSourceNavigation58(driver))return 0;
    if(!driver->source.active)return 1;
    if(driver->result!=CAR_DRIVER_OK || driver->base.result!=CAR_DRIVER_OK || driver->input.result!=CAR_DRIVER_OK)return 0;
    auto& source=driver->source;const auto* body=driver->base.physics.movement->bindings.state;
    const auto oldCurrent=source.path.current,oldPrevious=source.path.previous,oldNext=source.path.next;
    const float forward[3]{body->orientation[0],body->orientation[1],body->orientation[2]};
    if(!trackSourcePathRefresh(&source.path,body->position,forward,source.path.current.direction) ||
       !trackSourcePathUpdateSample(&source.path,body->position)) {
        driver->base.result=driver->result=CAR_DRIVER_MISSING_ROAD;return 0;
    }
    const auto selected=source.path.current.section;
    if(oldCurrent.section>=0 && selected!=oldCurrent.section && selected!=oldPrevious.section && selected!=oldNext.section) {
        // A genuine off-chain reacquisition cannot borrow the previous
        // road's command prefix. The native action/timers/RNG are retained.
        driverCommandInitialize(&driver->input.command);
        if(driver->base.action){driverCommandInitialize(&driver->base.action->command);driver->base.action->pathValid=0;}
        driverAIConnectionsClear(&driver->base);
    }
    ++source.sourceTicks;source.direction=source.path.current.direction;
    driver->roadBranch=source.direction>0;trafficSourcePublishRoad(driver);
    if(driver->result!=CAR_DRIVER_OK)driver->base.result=driver->result;
    return driver->result==CAR_DRIVER_OK && driver->base.result==CAR_DRIVER_OK;
}
int32_t trafficDriverSourceNavigationSample(const TrafficDriver* driver,int32_t offset,int32_t selector,float point[3])
{
    if(!trafficDriverSourceNavigation58(driver) || !point || (selector!=1 && selector!=2))return 0;
    const auto& path=driver->source.path;const auto* route=path.route;
    const auto valid=[&](const TrackSourcePathFrame& frame) {
        return route && frame.section>=0 && frame.section<route->sectionCount &&
            (frame.direction==1 || frame.direction==-1) && frame.node>=0 &&
            frame.node<route->sections[frame.section].nodeCount;
    };
    if(!valid(path.current))return 0;
    const int count=route->sections[path.current.section].nodeCount;
    const int before=path.current.direction>0?path.current.node:count-1-path.current.node;
    const int after=path.current.direction>0?count-1-path.current.node:path.current.node;
    const int previous=valid(path.previous)?route->sections[path.previous.section].nodeCount-1:0;
    const int next=valid(path.next)?route->sections[path.next.section].nodeCount-1:0;
    if(offset<-(before+previous) || offset>after+next)return 0;
    TrackSourcePathFrame frame{};DriverSourceRoadSample sample{};
    if(!trackSourcePathLocate(&path,offset,&frame) || !valid(frame) || !trackSourcePathSample(&path,offset,&sample))return 0;
    // The following half-edge may have the opposite stored orientation.
    // Its own frame, rather than the current section's sign, owns drive side.
    bool edge15=(frame.direction>0)==(route->sourceReflectLegacyY!=0);
    if(selector==2)edge15=!edge15;
    const auto* edge=edge15?sample.boundary15:sample.boundary12;
    for(int k=0;k<3;++k)point[k]=(sample.rawCenter[k]+edge[k])*.5f;
    return 1;
}
void trafficDriverSourceDeactivate(TrafficDriver* driver)
{
    auto* movement=driver->base.physics.movement;
    if(driver->source.active) {
        collisionShapeLock(movement->bindings.ownerMotion->collision->shape);
        driver->source.active=0;driver->source.inactiveSince=
            static_cast<float>(movement->bindings.environment->clock->worldTimer)*.00025f;
        if(auto* sound=driver->input.bindings.sound)
            if(sound->Activate(0)!=WORLD_AUDIO_OK)driver->result=CAR_DRIVER_INVALID_BINDING;
    }
    movement->bindings.ownerMotion->actionEnabled=0;
    *movement->bindings.controls=CarControls{};
    if(carMovementSetMode(movement,0)!=CAR_MOVEMENT_OK)driver->result=CAR_DRIVER_MOVEMENT_FAILURE;
}
int32_t trafficDriverSourcePlace(TrafficDriver* driver,const TrackSourcePathState* path,
    const float position[3],int32_t direction)
{
    if(!trafficDriverUsesSource(driver) || driver->source.active || !path || !path->route || (direction!=1 && direction!=-1))return 0;
    driver->source.path=*path;
    driver->source.path.choose=trackSourcePathTrafficChoose;driver->source.path.chooseContext=nullptr;
    driver->source.direction=direction;
    DriverSourceRoadSample sample;if(!trackSourcePathSample(&driver->source.path,0,&sample))return 0;
    float heading[3]={sample.tangent[0]*static_cast<float>(direction),sample.tangent[1]*static_cast<float>(direction),0};
    if(!trackSourcePathRefresh(&driver->source.path,position,heading,direction))return 0;
    const int32_t section=driver->source.path.current.section;
    if(section<0 || path->route->sourceSectionUseCounts[section]!=1u)return 0;
    collisionShapeUnlock(driver->base.physics.movement->bindings.ownerMotion->collision->shape);
    driver->source.active=1;driver->source.pedal=driver->source.steering=0;driver->source.airborneTicks=0;
    driver->source.recovery=0;driver->source.tickRemainder=0;
    driver->roadBranch=direction>0;trafficSourcePublishRoad(driver);
    if(driver->result==CAR_DRIVER_OK && trafficDriverSourceNavigation58(driver)) {
        driverCommandInitialize(&driver->input.command);
        trafficDriverResetAfterPlacement(driver);
    }
    return driver->result==CAR_DRIVER_OK;
}


const CarRecoveryGroup* trafficDriverCurrentGroup(TrafficDriver* driver,int32_t refreshIfMissing)
{
    return driverAICurrentGroup(&driver->base,refreshIfMissing);
}

const CarRecoveryPose* trafficDriverCurrentPose(TrafficDriver* driver,int32_t refreshIfMissing)
{
    return driverAICurrentPose(&driver->base,refreshIfMissing);
}

CarDriverResult trafficDriverGetResult(const TrafficDriver* driver)
{
    if(driver->result!=CAR_DRIVER_OK)return driver->result;
    if(driver->base.result!=CAR_DRIVER_OK)return driver->base.result;
    return driver->input.result;
}

void trafficDriverUpdateControls(TrafficDriver* driver,float elapsed)
{
    if(trafficDriverSourceNavigation58(driver)) {
        if(!driver->source.active)return;
        if(!trafficDriverSourceRefreshRoad(driver))return;
        aiControlsUpdate(&driver->input,elapsed);driver->result=driver->input.result;return;
    }
    if(trafficDriverUsesSource(driver)) {
        if(!std::isfinite(elapsed) || elapsed<0){driver->result=CAR_DRIVER_INVALID_BINDING;return;}
        driver->source.tickRemainder+=elapsed;
        while(driver->source.tickRemainder>=sourceControlStep) {
            driver->source.tickRemainder-=sourceControlStep;trafficSourceTick(driver);
            if(driver->result!=CAR_DRIVER_OK)break;
        }
        return;
    }
    aiControlsUpdate(&driver->input,elapsed);
    driver->result=driver->input.result;
}

int32_t trafficDriverHornActive(const TrafficDriver* driver)
{
    return aiControlsHornActive(&driver->input);
}

CarDriverResult trafficDriverSetHorn(TrafficDriver* driver,int32_t enabled)
{
    if(enabled)aiControlsStartHorn(&driver->input);
    else aiControlsStopHorn(&driver->input);
    return driver->result=driver->input.result;
}



void trafficDriverActionTarget(TrafficDriver* driver,float* speed,float* duration,float* tolerance)
{
    DriverAIBase* base=&driver->base;
    DriverAIRoadState* road=base->currentRoad;
    DriverAIAction* action=base->action;
    *speed=0;*duration=0;*tolerance=0;
    float roadSpeed=24.58650016784668f;
    float window=0;
    if(!trafficDriverSourceNavigation58(driver) && !driverAIRoadEmpty(road) &&
       carRecoveryOwnedPoseIndex(road->group,road->recovery.recoveryPose)>=0){
        const CarRecoveryGroup* group=road->group;
        const CarRecoveryPose* stop=NULL;
        const CarRecoveryPose* pose=road->recovery.recoveryPose;
        int32_t index=carRecoveryOwnedPoseIndex(group,pose);
        float distance=0;
        for(int32_t count=0;distance<75&&count<=18&&index<group->poseCount;++count,++index,++pose){
            const CarRecoveryConnection* connection=(pose->flags&255u)==255u?NULL:
                carRecoveryPointConnection(base->physics.movement->bindings.recoveryPoints,pose);
            if(connection&&(connection->flags&0x20u)&&!(connection->flags&0x08u)){
                stop=pose;break;
            }
            distance=distance+pose->segmentLength;
        }
        if(stop){
            window=2;
            roadSpeed=distance*.3278200030326843f;
            if(distance<10){
                const CarRecoveryConnection* connection=carRecoveryPointConnection(
                    base->physics.movement->bindings.recoveryPoints,stop);
                driverAIRoadAssign(road,carRecoveryConnectionGroup(base->physics.movement->bindings.recoveryPoints,connection),
                    carRecoveryConnectionPose(base->physics.movement->bindings.recoveryPoints,connection),0,0,
                    base->physics.movement->bindings.environment->clock->worldTimer);
                driver->roadBranch=driverAIRoadEmpty(road) ? 1 : trackRouteTrafficGroupForward(
                    base->physics.movement->bindings.recoveryPoints->route,road->group->id);
            }
        }
    }
    const DriverCommand* command=&action->command;
    if(command->count>=3){
        const int32_t middle=command->count/2;
        const float* middlePosition=command->points[middle].position;
        float arcMiddle[4];
        if((base->physics.movement->bindings.route->sourceRoadFlags&2u) &&
            !base->physics.movement->bindings.route->nativePreparedPaths && road->group && road->group->category==1){
            // Keep the original chord-angle speed rule at a physical arc
            // midpoint, independent of imported adapter-point density.
            DriverCommand sampled=*command;VehicleState origin{};
            origin.position=sampled.points[0].position;
            origin.velocity[0]=sampled.points[1].position[0]-sampled.points[0].position[0];
            origin.velocity[1]=sampled.points[1].position[1]-sampled.points[0].position[1];
            const int32_t now=base->physics.movement->bindings.environment->clock->worldTimer;
            sampled.closestPoint=0;sampled.closestTicks=now;
            float length=0;
            for(int32_t i=1;i<sampled.count;++i)length+=driverCommandDistanceThree(sampled.points[i-1].position,sampled.points[i].position);
            (void)driverCommandImportedTrafficPointAtDistance(&sampled,&origin,now,length*.5f,arcMiddle);
            middlePosition=arcMiddle;
        }
        float first[2]={middlePosition[0]-command->points[0].position[0],
                        middlePosition[1]-command->points[0].position[1]};
        float second[2]={command->points[command->count-1].position[0]-middlePosition[0],
                         command->points[command->count-1].position[1]-middlePosition[1]};
        vectorNormalize2(first,first);vectorNormalize2(second,second);
        if(first[0]*second[0]+first[1]*second[1]<.6399999856948853f){roadSpeed=10;window=2;}
    }
    roadSpeed=maximumFinite(roadSpeed,10);
    if(action->useRoadSpeed){*speed=roadSpeed;*duration=0;*tolerance=window;}
    else {*speed=action->targetSpeed;*duration=action->targetDuration;*tolerance=action->speedTolerance;}
    *speed=minimumFinite(*speed,roadSpeed);
}

void trafficDriverApplyAction(TrafficDriver* driver)
{
    DriverAIBase* base=&driver->base;
    driverAIActionBuildPlan(base->action,base,&base->perception);
    if(base->result!=CAR_DRIVER_OK)return;
    float speed,duration,tolerance;
    trafficDriverActionTarget(driver,&speed,&duration,&tolerance);
    aiControlsSetCommand(base->controls,&base->action->command);
    aiControlsSetTarget(base->controls,base->action->enabled,speed,duration,tolerance);
    driverCommandAdvance(&base->action->command,NULL,
        base->physics.movement->bindings.environment->clock->worldTimer,0);
}

int32_t trafficDriverAuthoredRoadSelector(const DriverAIBase* driver,const DriverAIRoadState* road)
{
    if(!driver || driver->kind!=CAR_DRIVER_TRAFFIC || !road || !road->group ||
        !road->group->nativeAuthoredTrafficProfiles || road->lane<0 || road->lane>=20)return 1;
    const auto* route=driver->physics.movement->bindings.route;
    if(!route || route->nativePreparedInputVersion<30u)return 1;
    return driverLaneSelectorForIndex(road->lane);
}

void trafficDriverSetAuthoredRoadSelector(TrafficDriver* driver,int32_t selector)
{
    if(!driver || selector<1 || selector>2)return;
    auto& base=driver->base;auto* road=base.currentRoad;
    if(!road || !road->group || !road->group->nativeAuthoredTrafficProfiles)return;
    const auto* route=base.physics.movement->bindings.route;
    if(!route || route->nativePreparedInputVersion<30u)return;
    const int lane=driverAILaneForClass(selector,base.physics.routeVehicleClass);
    if(lane<0 || lane>=20 || !(road->group->laneFlags[lane]&3u))return;
    driverAIRoadSetLane(road,lane,1,base.physics.movement->bindings.environment->clock->worldTimer);
    driverAIGoalSet(base.currentGoal,selector,nullptr,0);
}

void trafficDriverResetAfterPlacement(TrafficDriver* driver)
{
    const bool sourceNavigation=trafficDriverSourceNavigation58(driver)!=0;
    if(trafficDriverUsesSource(driver) && (!sourceNavigation || !driver->source.active))return;
    DriverAIBase* base=&driver->base;
    const bool imported=(base->physics.movement->bindings.route->sourceRoadFlags&1u)!=0;
    const auto* group=imported?base->currentRoad->group:base->perception.road.group;
    if(sourceNavigation)driver->roadBranch=driver->source.path.current.direction>0;
    else if(group)driver->roadBranch=trackRouteTrafficGroupForward(base->physics.movement->bindings.recoveryPoints->route,group->id);
    free(base->action);
    base->action=NULL;
    driverAIConnectionsClear(base);
    DriverAIAction* action=(DriverAIAction*)calloc(1,sizeof(*action));
    if(!action){base->result=driver->result=CAR_DRIVER_ALLOCATION_FAILURE;return;}
    base->action=driverAIActionInitializeCruise(action,0,-1,
        base->physics.movement->bindings.environment->clock->worldTimer);
    trafficDriverApplyAction(driver);
    driver->result=base->result;
}



static DriverAIAction* replaceAction(DriverAIBase* driver)
{
    free(driver->action);
    driver->action=NULL;
    DriverAIAction* action=(DriverAIAction*)malloc(sizeof(*action));
    if(!action)driver->result=CAR_DRIVER_ALLOCATION_FAILURE;
    return action;
}

static int32_t setMode(DriverAIBase* driver,int32_t mode)
{
    if(carMovementSetMode(driver->physics.movement,mode)==CAR_MOVEMENT_OK)return 1;
    driver->result=CAR_DRIVER_MOVEMENT_FAILURE;return 0;
}

static int32_t selectedThisFrame(const DriverAIBase* driver)
{
    const WorldSimulation* simulation=driver->environment->simulation;
    const Car* car=driver->physics.movement->bindings.owner;
    if(car->driverInfo->driverClass!=3)return driver->thinkDelay<=0.0f;
    const int32_t frame=simulation->clock->worldLoopCounter;
    if(!(frame&1))return 0;
    const World* world=simulation->world;
    // PAL visits six traffic slots on odd iterations of a 12-tick cycle.
    // Reuse these six fixed-time buckets for any additional native PC cars,
    // avoiding stale throttle targets when traffic count exceeds six.
    const auto tableIndex=static_cast<std::int32_t>(car->tableIndex);
    return tableIndex>=world->thirdGroupEnd && tableIndex<world->totalCars &&
        world->carTable[tableIndex]==car &&
        hp2::ai::GroupCarDue(frame/2,tableIndex-world->thirdGroupEnd,
            world->totalCars-world->thirdGroupEnd,6);
}

void trafficDriverThink(TrafficDriver* owner,float elapsed)
{
    const bool sourceNavigation=trafficDriverSourceNavigation58(owner)!=0;
    if(trafficDriverUsesSource(owner) && (!sourceNavigation || !owner->source.active))return;
    DriverAIBase* driver=&owner->base;
    CarMovement* movement=driver->physics.movement;
    DriverAIPerception* perception=&driver->perception;
    driver->thinkDelay=driver->thinkDelay-elapsed;
    if(!selectedThisFrame(driver))return;
    const auto syncZoneBranch=[&]() {
        const auto* route=movement->bindings.route;const auto* road=driver->currentRoad;
        if(route && route->nativePreparedInputVersion==31u && road && road->group &&
            (road->group->nativeAuthoredTrafficProfiles&4) && carRecoveryOwnedPoseIndex(road->group,road->recovery.recoveryPose)>=0)
            owner->roadBranch=trackRouteTrafficGroupForward(route,road->group->id);
    };
    syncZoneBranch();
    if(!sourceNavigation)driverAIConnectionsUpdate(driver);
    if(driver->result!=CAR_DRIVER_OK)return;
    driver->thinkDelay=driver->thinkDelay+0.20000000298023224f;
    driver->result=driverPerceptionUpdate(perception,&driver->physics,driver->environment,
        driver->currentRoad!=NULL);
    if(driver->result!=CAR_DRIVER_OK)return;
    driverAIUpdateRoad(driver);
    syncZoneBranch();
    if(driver->result!=CAR_DRIVER_OK||driverAIRoadEmpty(driver->currentRoad))return;
    const int32_t now=movement->bindings.environment->clock->worldTimer;
    if(driver->action){
        driverAIActionUpdateStatus(driver->action,driver,perception);
        if(driver->result!=CAR_DRIVER_OK)return;
        int32_t priority=driverAIActionFinished(driver->action)?-1:driver->action->priority;
        const int32_t recoveryTicks=(int32_t)((uint32_t)now-(uint32_t)driver->lastRecoveryActionTicks);
        if(priority<500&&2.0f<(float)recoveryTicks*0.0002500000118743628f){
            const int32_t next=driverAIActionRecoveryPriority(driver,perception);
            if(driver->result!=CAR_DRIVER_OK)return;
            if(priority<next){
                DriverAIAction* action=replaceAction(driver);
                if(!action)return;
                driver->action=driverAIActionInitializeRecovery(action,next,5.0f,-1.0f,now);
                driver->lastRecoveryActionTicks=now;priority=driver->action->priority;
            }
        }
        if(priority<500){
            const int32_t next=driverAIActionAirbornePriority(perception);
            if(driver->result!=CAR_DRIVER_OK)return;
            if(priority<next){
                DriverAIAction* action=replaceAction(driver);
                if(!action)return;
                driver->action=driverAIActionInitializeAirborne(action,next,-1.0f,now);
                priority=driver->action->priority;
            }
        }
        if(priority<400){
            CarMovement* target=NULL;
            const int32_t next=driverAIActionContactPriority(driver,perception,&target);
            if(driver->result!=CAR_DRIVER_OK)return;
            if(priority<next){
                free(driver->action);driver->action=NULL;
                driverAIReactToTarget(driver,target,perception);
                if(driver->result!=CAR_DRIVER_OK)return;
                DriverAIAction* action=(DriverAIAction*)malloc(sizeof(*action));
                if(!action){driver->result=CAR_DRIVER_ALLOCATION_FAILURE;return;}
                driver->action=driverAIActionInitializeContact(action,next,0.0f,target,now);
                priority=driver->action->priority;
            }
        }
        if(priority<400){
            CarMovement* target=NULL;
            DriverAIGoal goal;
            driverAIGoalInitialize(&goal);
            float collisionTime=0.0f;
            int32_t pathClear=1,followTarget=0;
            const int32_t next=driverAIActionCollisionAvoidancePriority(driver,perception,
                &target,&goal,&collisionTime,&pathClear,&followTarget);
            if(driver->result!=CAR_DRIVER_OK)return;
            if(priority<next){
                DriverAIAction* action=replaceAction(driver);
                if(!action)return;
                driver->action=driverAIActionInitializeCollisionAvoidance(action,next,0.0f,target,
                    (float)(uint32_t)pathClear,followTarget,0,now);
                perception->goal=goal;
                driverAIReactToTarget(driver,target,perception);
                if(driver->result!=CAR_DRIVER_OK)return;
                if(movement->mode==2&&!setMode(driver,4))return;
                priority=driver->action->priority;
            }
        }
        if(priority<600){
            const int32_t next=driverAIActionYieldingPriority(driver);
            if(driver->result!=CAR_DRIVER_OK)return;
            if(priority<next){
                DriverAIAction* action=replaceAction(driver);
                if(!action)return;
                driver->action=driverAIActionInitializeYielding(action,next,-1.0f,driver->activePerception,
                    driver->currentRoad,-999.0f,now);
                if(movement->mode==2&&!setMode(driver,4))return;
                priority=driver->action->priority;
            }
        }
        if(priority<0){
            DriverAIAction* action=replaceAction(driver);
            if(!action)return;
            driver->action=driverAIActionInitializeCruise(action,0,-1.0f,now);
        }
    }
    if(!driver->action){
        DriverAIAction* action=(DriverAIAction*)malloc(sizeof(*action));
        if(!action){driver->result=CAR_DRIVER_ALLOCATION_FAILURE;return;}
        driver->action=driverAIActionInitializeCruise(action,0,-1.0f,now);
    }
    if(driverAIGoalUsesRoad(driver->currentGoal->kind)){
        const int32_t lane=driverAILaneForClass(driver->currentGoal->kind,driver->physics.routeVehicleClass);
        if(driver->currentRoad->lane!=lane)driverAIRoadSetLane(driver->currentRoad,lane,0,now);
    }
    trafficDriverApplyAction(owner);
    owner->result=driver->result;
}

CarDriverResult trafficDriverInitialize(TrafficDriver* driver,CarMovement* movement,
    const DriverPhysicsVehicle* physics,DriverAIEnvironment* environment,
    const GameTime* clock,struct CarSoundState* sound)
{
    if (!driver) return CAR_DRIVER_INVALID_BINDING;
    memset(driver,0,sizeof(*driver));
    CarDriverResult result=driverAIInitialize(&driver->base,movement,physics,environment,&driver->input,CAR_DRIVER_TRAFFIC);
    if (result!=CAR_DRIVER_OK) return driver->result=result;
    driver->base.owner.traffic=driver;
    const AIControlsBindings input={movement,&driver->base.physics,sound,clock};
    result=aiControlsInitialize(&driver->input,&input);
    if (result!=CAR_DRIVER_OK) {
        driverAIDispose(&driver->base);return driver->result=result;
    }
    driver->roadBranch=1;driver->base.actionCode=11;
    driver->base.thinkDelay=(float)(int16_t)movement->bindings.owner->tableIndex*-.01428571529686451f;
    driverAIBindBelt(&driver->base);
    if((movement->bindings.route->sourceRoadFlags&2u) &&
        (!movement->bindings.route->nativePreparedPaths || movement->bindings.route->nativePreparedInputVersion>=33u)) {
        driver->sourcePolicy=1;driver->source.direction=-1;
        trackSourcePathInitialize(&driver->source.path,movement->bindings.route,trackSourcePathTrafficChoose,nullptr);
        collisionShapeLock(movement->bindings.ownerMotion->collision->shape);
    }
    return driver->result=CAR_DRIVER_OK;
}

void trafficDriverDispose(TrafficDriver* driver)
{
    if(trafficDriverUsesSource(driver) && !driver->source.active)
        collisionShapeUnlock(driver->base.physics.movement->bindings.ownerMotion->collision->shape);
    aiControlsDispose(&driver->input);driverAIDispose(&driver->base);
}

// PAL18CAE8: independent route-number bands for the real roadBranch owner.
void trafficDriverGetRouteNumbersToUse(const TrafficDriver* driver,int32_t* first,int32_t* last)
{
    const auto* movement=driver->base.physics.movement;
    const auto* road=movement ? movement->bindings.recoveryPoints : nullptr;
    const TrackRoute* route=road ? road->route : nullptr;
    const auto* current=driver->base.currentRoad;
    const int branch=route && route->nativePreparedInputVersion==31u && current && current->group &&
        (current->group->nativeAuthoredTrafficProfiles&4)?trackRouteTrafficGroupForward(route,current->group->id):driver->roadBranch;
    *first=trackRouteTrafficGroupFirst(route,branch);
    *last=*first+trackRouteTrafficGroupCount(route)-1;
}

// Complete original inline setter PAL18D030, final AI base field+2D0.
void trafficDriverSetDirection(TrafficDriver* driver,int32_t roadBranch)
{
    driver->roadBranch=roadBranch;
}


int32_t driverAIGoalUsesRoad(int32_t kind)
{
    return 1<=kind&&kind<=4;
}

#include "indep/inc/Replay.hpp"
// Full PAL18C478..18C4D4.
void trafficDriverSnapshot(TrafficDriver* driver,ReplaySnapshot* snapshot)
{
    replaySnapshotBeginSection(snapshot,nullptr,"TrafficDriver");
    if(snapshot->wireFormat==REPLAY_SNAPSHOT_NATIVE && snapshot->nativeStateVersion>=22u) {
        replaySnapshotMoveData(snapshot,&driver->sourcePolicy,1,4,0);
        if(driver->sourcePolicy<0 || driver->sourcePolicy>1 ||
            (driver->sourcePolicy && (!(driver->base.physics.movement->bindings.route->sourceRoadFlags&2u) ||
                (driver->base.physics.movement->bindings.route->nativePreparedPaths && snapshot->nativeStateVersion<33u)))) {
            snapshot->result=REPLAY_SNAPSHOT_UNRESOLVED_REFERENCE;return;
        }
    } else if(snapshot->restoring)driver->sourcePolicy=0;
    else if(driver->sourcePolicy) { snapshot->result=REPLAY_SNAPSHOT_NONCANONICAL_EXTENSION;return; }
    replaySnapshotMoveData(snapshot,&driver->roadBranch,1,4,0);
    driverAISnapshot(&driver->base,snapshot);
    if(driver->sourcePolicy) {
        auto& source=driver->source;
        trackSourcePathSnapshot(&source.path,snapshot);
        replaySnapshotMoveFloat(snapshot,&source.tickRemainder);
        replaySnapshotMoveFloat(snapshot,&source.pedal);replaySnapshotMoveFloat(snapshot,&source.steering);
        replaySnapshotMoveFloat(snapshot,&source.wantedSpeed);
        replaySnapshotMoveData(snapshot,source.target,12,-1,0);
        replaySnapshotMoveFloat(snapshot,&source.inactiveSince);
        replaySnapshotMoveData(snapshot,source.lastPosition,12,-1,0);
        replaySnapshotMoveData(snapshot,&source.active,1,4,0);
        replaySnapshotMoveData(snapshot,&source.direction,4,-1,0);
        replaySnapshotMoveData(snapshot,&source.airborneTicks,4,-1,0);
        replaySnapshotMoveData(snapshot,&source.recovery,4,-1,0);
        replaySnapshotMoveData(snapshot,&source.selectedLane,4,-1,0);
        replaySnapshotMoveData(snapshot,&source.sourceTicks,4,-1,0);
    }
    replaySnapshotEndSection(snapshot);
}
