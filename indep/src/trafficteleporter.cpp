#include "indep/inc/World.hpp"
#include "indep/inc/CarInfo.hpp"
#include "indep/inc/RaceParameters.hpp"
#include "indep/inc/Player.hpp"
#include "indep/inc/Car.hpp"
#include "indep/inc/TrackRoute.hpp"
#include "indep/inc/Race.hpp"
#include "indep/inc/TrafficDriver.hpp"
#include "indep/inc/DrivingChoice.hpp"
#include "indep/inc/Replay.hpp"
#include "bware/inc/bMath.hpp"
#include "bware/inc/bWare.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cfloat>
#include <cstring>
#include <new>
#include <memory>
#include <vector>

struct TrafficScheduler {
    TrafficSchedulerBindings bindings;
    const hp2::CarInfoResource* carInfo;
    float remainingSeconds;
    uint32_t cursor;
    std::vector<uint32_t> forwardTotals;
    std::vector<uint32_t> reverseTotals;
    WorldServicesResult result;
    int32_t sourcePolicy;
};

namespace {
CarMovement* Movement(Car* car)
{
    return static_cast<CarMovement*>(car->movement);
}

bool preparedTrafficLifecycle(const TrafficScheduler& scheduler)
{
    const auto* route=scheduler.bindings.race->route;
    if(!(route->sourceRoadFlags&2u) || !route->nativePreparedPaths)return false;
    const auto* frame=hp2::WorldCarBindings(*scheduler.bindings.world).frame;
    return frame && frame->replayManager && frame->replayManager->nativeStateVersion>=26u;
}

bool authoredTrafficFlow(const CarRecoveryPointRegistry* road)
{
    return road->route->nativePreparedInputVersion>=30u &&
        std::any_of(road->groups,road->groups+road->groupCount,
            [](const CarRecoveryGroup& group){return group.nativeAuthoredTrafficProfiles!=0;});
}

void trafficSchedulerFillTotals(const CarRecoveryPointRegistry* road,
    std::vector<uint32_t>& totals, int32_t firstGroup)
{
    // Preserve the native twenty cumulative slots. Only PCR1v2's explicit
    // bank owner can contain more groups than that original host storage.
    totals.resize(road->route->sourceRoadFlags&16u ?
        static_cast<size_t>(trackRouteTrafficGroupCount(road->route)):20u);
    uint32_t count=0;
    const bool authoredFlow=authoredTrafficFlow(road);
    for (size_t i=0; i<totals.size(); ++i) {
        const int32_t id=firstGroup+static_cast<int32_t>(i);
        const CarRecoveryGroup* group=nullptr;
        if(i<static_cast<size_t>(trackRouteTrafficGroupCount(road->route)))
            for (size_t index=0; index<road->groupCount; ++index)
                if (road->groups[index].id==id) {group=&road->groups[index];break;}
        if (group && (!authoredFlow || group->nativeTrafficPlacementEligible))count+=static_cast<uint32_t>(group->poseCount);
        totals[i]=count;
    }
}

float trafficSchedulerThinkInterval(const TrafficScheduler* scheduler)
{
    if(scheduler->bindings.race->route->nativePreparedInputVersion>=34u && scheduler->sourcePolicy) {
        // PC reset_pursuit_schedule: traffic rule1 uses20seconds plus the
        // actual human/racer/cop population. The imported PC variant uses
        // that first enabled rule explicitly; factory rule0 disables it.
        // Native PS2 density remains a separate setting for stock routes.
        return 20.0f+static_cast<float>(scheduler->bindings.world->thirdGroupEnd);
    }
    if(scheduler->bindings.race->route->nativePreparedInputVersion>=33u && scheduler->sourcePolicy)
        return 1.0f; // Native density owns the33 pool size; never a negative gain.
    const float density=scheduler->bindings.parameters->trafficDensity;
    const float scaled=(1.0f-density)*15.0f;
    return scaled+1.0f;
}
void trafficSchedulerSetThinkTime(TrafficScheduler* scheduler)
{
    scheduler->remainingSeconds=trafficSchedulerThinkInterval(scheduler);
}

int32_t trafficSchedulerForwardsOrBackwards(TrafficScheduler* scheduler)
{
    int32_t forward=worldRandomFloat(scheduler->bindings.world,1.0f)<
        scheduler->bindings.parameters->opposingTrafficProbability;
    if(authoredTrafficFlow(scheduler->bindings.road) &&
        !(forward?scheduler->forwardTotals:scheduler->reverseTotals).back() &&
        (forward?scheduler->reverseTotals:scheduler->forwardTotals).back())forward=!forward;
    return forward;
}

int32_t trafficSchedulerCheckVisibility(TrafficScheduler* scheduler,float distance)
{
    const auto* route=scheduler->bindings.world;
    const float delta=worldGetClosestSignedTrackDelta(route,distance,
        scheduler->bindings.race->route->length);
    return std::fabs(delta)<250.0f;
}

[[maybe_unused]] int32_t trafficSchedulerTooClosePoint(TrafficScheduler* scheduler,const float point[2],
    const Car* excluded,int32_t includeInactive)
{
    World* world=scheduler->bindings.world;
    for (Car* car=world->carList.next; car!=&world->carList; car=car->next) {
        if (car==excluded) continue;
        const CarMotionState* motion=Movement(car)->bindings.ownerMotion;
        if (carMotionTransitionFlag(motion)) continue;
        if (!includeInactive && !motion->actionEnabled) continue;
        const float x=point[0]-car->position[0];
        const float y=point[1]-car->position[1];
        if (std::sqrt(x*x+y*y)<100.0f) return 1;
    }
    return 0;
}

int32_t trafficSchedulerTooCloseDistance(TrafficScheduler* scheduler,float distance,
    const Car* excluded,int32_t includeInactive)
{
    World* world=scheduler->bindings.world;
    const TrackRoute* route=scheduler->bindings.race->route;
    for (Car* car=world->carList.next; car!=&world->carList; car=car->next) {
        if (car==excluded) continue;
        const auto* movement=Movement(car);
        if (carMotionTransitionFlag(movement->bindings.ownerMotion)) continue;
        if (!includeInactive && !movement->bindings.ownerMotion->actionEnabled) continue;
        const float delta=trackRouteDistanceDifference(route,distance,movement->routeLocation.distance);
        if (car->driverInfo->driverClass==3) {
            if (std::fabs(delta)<100.0f) return 1;
        } else if (delta<100.0f && 0.0f<delta) return 1;
    }
    return 0;
}

} // namespace

int32_t trafficSchedulerCanPlaceCar(TrafficScheduler* scheduler,const CarRecoverySelection* selection,
    Car* excluded,int32_t includeInactive)
{
    const RaceFrame* race=scheduler->bindings.race;
    // Source traffic activation ends on a cost1 section of the player's
    // future path. The imported placement bit retains that eligibility and
    // the actual sprint start/finish interval; random retry exhaustion must
    // not turn a retained service/prestart/cut node into an admissible spawn.
    if((race->route->sourceRoadFlags&1u) && !(selection->pose->flags&0x8000u))return 0;
    // A legacy wire spawn bit is not source activation eligibility. Some
    // independent racer cuts retain that bit. The immutable chain metadata
    // comes from the actual source sections, not their width or proximity.
    if(preparedTrafficLifecycle(*scheduler) && !selection->group->nativeTrafficPlacementEligible)return 0;
    if((race->route->sourceRoadFlags&1u) && !race->route->sourceDriveCircuit) {
        bool ahead=false;
        const auto* world=scheduler->bindings.world;
        for(int index=0;index<world->firstGroupEnd;++index)
            ahead|=trackSourceDrivePointAhead(race->route,world->carTable[index]->position,
                selection->pose->position,1)>0;
        if(!ahead)return 0;
    }
    const uint32_t bits=static_cast<uint32_t>(scheduler->bindings.clock->worldTimer)-
        static_cast<uint32_t>(race->startTicks);
    int32_t elapsedTicks;std::memcpy(&elapsedTicks,&bits,sizeof(elapsedTicks));
    const float elapsed=static_cast<float>(elapsedTicks)*0.0002500000118743628f;
    // The PAL opening checkpoint exclusion presumes a circuit longer than
    // 4000m. On an imported shorter circuit its wrapped +/-2000m interval
    // covers every road pose, permanently leaving the traffic pool empty.
    // Imported layouts use the ordinary offscreen, spacing and source-road
    // fit checks below; retain this original opening rule for stock tracks.
    if (elapsed<20.0f && !(race->route->sourceRoadFlags&1u)) {
        if (race->previousCheckpoint<0 || race->previousCheckpoint>=5) {
            scheduler->result=WORLD_SERVICES_INVALID_BINDING;
            return 0;
        }
        const float scaled=race->route->length*0.009999999776482582f;
        const float checkpoint=scaled*race->checkpointPositions[race->previousCheckpoint];
        if (std::fabs(trackRouteDistanceDifference(race->route,
            selection->pose->routeDistance,checkpoint))<2000.0f) return 0;
    }
    if (trafficSchedulerCheckVisibility(scheduler,selection->pose->routeDistance)) return 0;
    return !trafficSchedulerTooCloseDistance(scheduler,selection->pose->routeDistance,excluded,includeInactive);
}

namespace {
// V4 selects one of the native per-class pair once for this traffic
// appearance. Stable driver-slot parity adds no RNG state or replay field.
// This projected value is used only by read-only placement/fit queries;
// live controllers always retain the original registry group/pose.
int32_t trafficSchedulerAuthoredLanePose(const CarRecoverySelection& selection,
    const TrackRoute* route,const hp2::CarDefinition& car,int32_t driverNumber,CarRecoveryPose& projected)
{
    if(!route || route->nativePreparedInputVersion<30u || !selection.group->nativeAuthoredTrafficProfiles)return -1;
    const int selector=(static_cast<uint32_t>(driverNumber)&1u)+1;
    const int lane=driverAILaneForClass(selector,car.routeVehicleClass);
    hp2::Require(lane>=0 && lane<20 && (selection.group->laneFlags[lane]&3u),
        "Traffic placement lost its enabled class-specific authored profile");
    projected=*selection.pose;
    const float across=static_cast<float>(projected.laneOffsetsQuantized[lane])/256.0f;
    float point[4];driverRoadPointPosition(selection.pose,point,0.0f,across);
    std::copy_n(point,3,projected.position);
    projected.halfWidths[0]+=across;projected.halfWidths[1]-=across;
    return lane;
}

bool trafficSchedulerFitsRestoredVehicle(const TrafficScheduler& scheduler,
    const CarRecoveryPose& pose,const hp2::CarDefinition& car)
{
    if(!(scheduler.bindings.race->route->sourceRoadFlags&1u) &&
        !hp2::IsRestoredTrafficModel(scheduler.carInfo->OriginalModel(static_cast<std::size_t>(car.modelCode))))return true;
    const auto& bindings=hp2::WorldCarBindings(*scheduler.bindings.world);
    const auto key=hashString((car.baseName+"_A").c_str());
    const EditorMarkerSolid* body=nullptr;
    const auto& models=bindings.render->resources->Models();
    for(auto* catalogue=&models;catalogue && !body;catalogue=catalogue->nextCatalogue)
        for(std::size_t index=0;index<catalogue->solidCount;++index)
            if(catalogue->solids[index].key==key) {body=&catalogue->solids[index];break;}
    if(!body)return false;

    // The three restored vehicles use the same driver and placement code
    // as stock traffic. Screen proposed poses before constructing or moving
    // a live car: the generic route point only describes the road centre.
    const auto halfWidth=std::max(std::fabs(body->minimum[1]),std::fabs(body->maximum[1]));
    if(pose.halfWidths[0]<halfWidth || pose.halfWidths[1]<halfWidth)return false;
    const auto halfLength=std::max(std::fabs(body->minimum[0]),std::fabs(body->maximum[0]));
    const auto groundToOrigin=car.wheels[3].radius-car.wheels[3].position[2];
    const auto roofHeight=body->maximum[2]+groundToOrigin;
    if(!std::isfinite(halfLength) || !std::isfinite(halfWidth) ||
        !std::isfinite(roofHeight) || roofHeight<=0.0f)return false;
    TerrainSurface terrain{};
    terrainSurfaceInitialize(&terrain,bindings.topology);
    const std::unique_ptr<TerrainSurface,decltype(&terrainSurfaceDispose)> releaseTerrain(&terrain,terrainSurfaceDispose);
    terrainSurfaceUpdate(&terrain,pose.position,std::hypot(halfLength,halfWidth)+1.0f,nullptr);
    const auto hit=[&](const float first[4],const float second[4],std::uint8_t flags) {
        for(std::size_t index=terrain.groundCount;index<terrain.polygonCount;++index) {
            const auto* polygon=terrain.polygons[index];
            if((polygon->flags&flags) && terrainPolygonIntersectSegment(polygon,first,second,nullptr))return true;
        }
        return false;
    };
    for(const auto& wheel:car.wheels) {
        float point[4],roof[4];
        driverRoadPointPosition(&pose,point,wheel.position[0],-wheel.position[1]);
        terrain.lastGround=nullptr;
        terrain.importedGroundLayer=0; // Select the ground layer at each wheel's own height.
        bool found=false;
        const float ground=terrainSurfaceElevation(&terrain,point,nullptr,nullptr,&found);
        if(!found || std::fabs(ground-point[2])>1.0f)return false;
        std::copy_n(point,4,roof);
        point[2]=ground+0.1f;roof[2]=ground+roofHeight;
        if(hit(point,roof,8u))return false;
    }
    float corners[4][4];
    driverRoadPointPosition(&pose,corners[0],body->minimum[0],-halfWidth);
    driverRoadPointPosition(&pose,corners[1],body->maximum[0],-halfWidth);
    driverRoadPointPosition(&pose,corners[2],body->maximum[0],halfWidth);
    driverRoadPointPosition(&pose,corners[3],body->minimum[0],halfWidth);
    for(auto& corner:corners)corner[2]+=roofHeight*0.5f;
    for(std::size_t index=0;index<4;++index)
        if(hit(corners[index],corners[(index+1)%4],2u))return false;
    return !hit(corners[0],corners[2],2u) && !hit(corners[1],corners[3],2u);
}

Car* trafficSchedulerRandomPlayerCar(TrafficScheduler* scheduler)
{
    auto* players=scheduler->bindings.players;
    const uint32_t index=worldRandomBounded(scheduler->bindings.world,static_cast<uint32_t>(players->count));
    return players->players[index]->car->bindings.owner;
}

int32_t trafficSchedulerPickRandomSkin(TrafficScheduler* scheduler,const hp2::CarDefinition& car)
{
    const int32_t count=scheduler->carInfo->AvailableSkinCount(static_cast<size_t>(car.modelCode));
    if (!count) return 0;
    const int32_t choice=static_cast<int32_t>(worldRandomBounded(scheduler->bindings.world,static_cast<uint32_t>(count)));
    return scheduler->carInfo->AvailableSkinNumber(static_cast<size_t>(car.modelCode),choice,
        *scheduler->bindings.alternatePursuitSkin!=0);
}

WorldServicesResult trafficSchedulerSwitchSkin(TrafficScheduler* scheduler,Car* car)
{
    const auto& definition=scheduler->carInfo->Car(static_cast<size_t>(Movement(car)->info.modelCode));
    const int32_t skin=trafficSchedulerPickRandomSkin(scheduler,definition);
    if (skin!=car->driverInfo->appearance.skinNumber && carSwitchSkin(car,skin)!=CAR_APPEARANCE_OK)
        return scheduler->result=WORLD_SERVICES_OWNER_FAILURE;
    return WORLD_SERVICES_OK;
}

static CarRecoverySelection sourceTrafficLanePose(const CarRecoveryPointRegistry* road,
    const CarRecoveryPose* source,int32_t forward)
{
    CarRecoverySelection result{};double best=DBL_MAX;
    const float offset=forward?source->halfWidths[1]*0.5f:-source->halfWidths[0]*0.5f;
    const float expected[]{source->position[0]+source->direction[1]*offset,
        source->position[1]-source->direction[0]*offset,source->position[2]};
    for(size_t gi=0;gi<road->groupCount;++gi) {
        const auto& group=road->groups[gi];
        if(group.category!=1 || trackRouteTrafficGroupForward(road->route,group.id)!=forward)continue;
        for(int pi=0;pi<group.poseCount;++pi) {
            const auto& pose=group.poses[pi];
            if(!(pose.flags&0x8000u) || pose.routeDistance!=source->routeDistance)continue;
            // Match the exact source AIP half-edge position. The native
            // traffic basis follows its own shifted polyline, so its normal
            // cannot reconstruct the unshifted AIP centre on a bend.
            double distance=0;bool same=true;
            for(int a=0;a<3;++a) {
                const double delta=double(pose.position[a])-expected[a];distance+=delta*delta;
                const float rounding=8.0f*FLT_EPSILON*std::max(1.0f,std::fabs(source->position[a]));
                same&=std::fabs(delta)<=rounding;
            }
            if(same && distance<best){best=distance;result={&group,&pose};}
        }
    }
    return result;
}

static bool sourceTrafficAdvanceSample(const CarRecoveryPointRegistry* road,
    CarRecoverySelection& cursor,int& sections)
{
    const auto* pose=cursor.pose;
    // Original AIP nodes remain in the racer bank. Only the extra native
    // coincident decision record is skipped when counting source samples.
    for(int decisions=0;decisions<3;++decisions) {
        const auto* link=(pose->flags&255u)==255u?nullptr:carRecoveryPointConnection(road,pose);
        if(link && !(link->flags&8u) && (link->flags&7u)==2u) {
            if(++sections>1)return false;
            cursor={carRecoveryConnectionGroup(road,link),carRecoveryConnectionPose(road,link)};
            return cursor.group && cursor.pose && cursor.group->category==0;
        }
        const int next=carRecoveryOwnedPoseIndex(cursor.group,pose)+1;
        if(next>=cursor.group->poseCount)return false;
        const auto* following=&cursor.group->poses[next];
        if(pose->segmentLength==0 && pose->position[0]==following->position[0] &&
            pose->position[1]==following->position[1] && pose->position[2]==following->position[2]) {
            pose=following;continue;
        }
        cursor.pose=following;return true;
    }
    return false;
}

static bool trafficSchedulerSourceFuturePoint(TrafficScheduler* scheduler,Car* reference,
    int32_t forward,const hp2::CarDefinition& definition,Car* excluded,CarRecoverySelection& output)
{
    const auto* road=scheduler->bindings.road;auto* movement=Movement(reference);
    CarRecoverySelection cursor{carDriverCurrentGroup(reference->Driver(),1),carDriverCurrentPose(reference->Driver(),1)};
    if(carRecoveryOwnedPoseIndex(cursor.group,cursor.pose)<0 || cursor.group->category!=0)return false;
    hp2::ScopedTerrainSurface ground(movement->bindings.environment->contact.terrain);
    terrainImportedBoundaryUpdate(ground.Get(),movement->bindings.state->position,1);
    bool found=false;int sections=0;
    // PC assign_pursuer_retained is the traffic-list activation callback:
    // it samples index10,20,... of the actual player's current/next Path,
    // skips authored section cost>1, and stops at the first missing loaded
    // ground. These are source node indices, not a guessed metre interval.
    for(size_t sample=1;sample<static_cast<size_t>(road->route->nodeCount);++sample) {
        if(!sourceTrafficAdvanceSample(road,cursor,sections))break;
        if(sample%10)continue;
        if(road->route->sourceSectionUseCounts[cursor.group->id]>1u)continue;
        bool hasGround=false;
        (void)terrainSurfaceElevationInWindow(ground.Get(),cursor.pose->position,nullptr,nullptr,&hasGround);
        if(!hasGround)break;
        const auto lane=sourceTrafficLanePose(road,cursor.pose,forward);
        if(!lane.pose || !trafficSchedulerCanPlaceCar(scheduler,&lane,excluded,0) ||
            !trafficSchedulerFitsRestoredVehicle(*scheduler,*lane.pose,definition))continue;
        output=lane;found=true;
    }
    return found;
}

static WorldServicesResult trafficSchedulerPlaceExisting(TrafficScheduler* scheduler,Car* car,
    const CarRecoverySelection& selection,Car* reference=nullptr)
{
    auto* movement=Movement(car);
    const auto& definition=scheduler->carInfo->Car(static_cast<size_t>(movement->info.modelCode));
    CarRecoveryPose projected{};
    const int lane=trafficSchedulerAuthoredLanePose(selection,movement->bindings.route,definition,car->driverInfo->driverNumber,projected);
    if(lane>=0)carMovementRecoverTrafficLane(movement,selection.group,selection.pose,24.58650016784668f,lane);
    else carMovementRecover(movement,selection.group,selection.pose,24.58650016784668f,1.0f,0,0);
    if(movement->result!=CAR_MOVEMENT_OK || carMovementSetMode(movement,2)!=CAR_MOVEMENT_OK)
        return scheduler->result=WORLD_SERVICES_OWNER_FAILURE;
    if(reference && (scheduler->bindings.race->route->sourceRoadFlags&1u)) {
        // PC activation samples only the actual target player's loaded
        // compartments. Carry that source occurrence into this native body's
        // reset rather than globally guessing an overlapping occurrence.
        const auto* owner=Movement(reference)->bindings.environment->contact.terrain;
        auto* terrain=movement->bindings.environment->contact.terrain;
        terrainSurfaceReset(terrain);terrain->importedBoundaryOrdinal=owner->importedBoundaryOrdinal;
        terrainImportedBoundaryUpdate(terrain,selection.pose->position,1);
        terrain->importedBoundaryForward=trackRouteTrafficGroupForward(scheduler->bindings.race->route,selection.group->id);
        carMovementUpdateTerrainPose(movement);
    }
    const auto result=trafficSchedulerSwitchSkin(scheduler,car);
    if(result!=WORLD_SERVICES_OK)return result;
    auto* frame=car->Frame();
    if(!frame || frame->movement!=movement)return scheduler->result=WORLD_SERVICES_INVALID_BINDING;
    carFrameClearDisabledWheels(frame);
    return WORLD_SERVICES_OK;
}

WorldServicesResult trafficSchedulerTryTeleportCar(TrafficScheduler* scheduler,Car* car)
{
    int32_t forward=trafficSchedulerForwardsOrBackwards(scheduler);
    Car* reference=trafficSchedulerRandomPlayerCar(scheduler);
    auto* movement=Movement(car);
    const auto* referenceMovement=Movement(reference);
    const auto& definition=scheduler->carInfo->Car(static_cast<size_t>(movement->info.modelCode));
    const TrackRoute* route=scheduler->bindings.race->route;
    if((route->sourceRoadFlags&1u) && !route->nativePreparedPaths) {
        CarRecoverySelection selected{};
        if(!trafficSchedulerSourceFuturePoint(scheduler,reference,forward,definition,car,selected))return WORLD_SERVICES_OK;
        return trafficSchedulerPlaceExisting(scheduler,car,selected,reference);
    }
    const float initialDelta=trackRouteDistanceDifference(route,movement->routeLocation.distance,
        referenceMovement->routeLocation.distance);
    CarRecoverySelection selection{};
    if (!carRecoverySelectPose(&selection,scheduler->bindings.road,
        referenceMovement->bindings.state->position,forward?2:3,
        route->sourceRoadFlags&1u?CAR_RECOVERY_USE_ELEVATION:0u,0.0f)) return WORLD_SERVICES_OK;
    if(authoredTrafficFlow(scheduler->bindings.road) && (selection.group->nativeAuthoredTrafficProfiles&2)) {
        forward=!forward;
        if(!carRecoverySelectPose(&selection,scheduler->bindings.road,
            referenceMovement->bindings.state->position,forward?2:3,
            route->sourceRoadFlags&1u?CAR_RECOVERY_USE_ELEVATION:0u,0.0f) ||
            (selection.group->nativeAuthoredTrafficProfiles&2))return WORLD_SERVICES_OK;
    }
    CarRecoverySelection next{};
    if (carRecoveryFindFollowingBranches(scheduler->bindings.road,&next,1,
        selection.group,selection.pose,250.0f,forward)!=1) return WORLD_SERVICES_OK;
    selection=next;
    for (unsigned attempt=0;;++attempt) {
        const float delta=trackRouteDistanceDifference(route,selection.pose->routeDistance,
            referenceMovement->routeLocation.distance);
        CarRecoveryPose projected{};
        const int lane=trafficSchedulerAuthoredLanePose(selection,route,definition,car->driverInfo->driverNumber,projected);
        const CarRecoverySelection placement{selection.group,lane>=0?&projected:selection.pose};
        if (trafficSchedulerCanPlaceCar(scheduler,&placement,car,0) &&
            trafficSchedulerFitsRestoredVehicle(*scheduler,*placement.pose,definition)) {
            if (0.0f<initialDelta && initialDelta<delta) return WORLD_SERVICES_OK;
            if (delta<0.0f) return WORLD_SERVICES_OK;
            // Native PC lifecycle correction: this offscreen placement is a
            // new traffic appearance, although the original reuses its Car.
            // ResetCore has already rebuilt its wheel pose/mover. Retire the
            // old puncture only after placement and skin selection succeed;
            // ordinary recovery and rejected placements retain their damage.
            return trafficSchedulerPlaceExisting(scheduler,car,selection);
        }
        if (scheduler->result!=WORLD_SERVICES_OK) return scheduler->result;
        if(attempt==99 && ((route->sourceRoadFlags&1u) ||
            hp2::IsRestoredTrafficModel(scheduler->carInfo->OriginalModel(static_cast<std::size_t>(definition.modelCode)))))
            return WORLD_SERVICES_OK;
        if (carRecoveryFindFollowingBranches(scheduler->bindings.road,&next,1,
            selection.group,selection.pose,50.0f,forward)!=1) return WORLD_SERVICES_OK;
        selection=next;
    }
}

int32_t ValidBinding(const TrafficSchedulerBindings* bindings,const hp2::CarInfoResource* carInfo)
{
    return bindings && bindings->world && bindings->clock && bindings->parameters &&
        bindings->race && bindings->race->route && bindings->players && bindings->road &&
        bindings->alternatePursuitSkin && carInfo && carInfo->CarsLoaded() && carInfo->SkinsLoaded();
}

TrafficScheduler* trafficSchedulerInitialize(TrafficScheduler* scheduler)
{
    const auto* route=scheduler->bindings.road->route;
    trafficSchedulerFillTotals(scheduler->bindings.road,scheduler->forwardTotals,trackRouteTrafficGroupFirst(route,1));
    trafficSchedulerFillTotals(scheduler->bindings.road,scheduler->reverseTotals,trackRouteTrafficGroupFirst(route,0));
    trafficSchedulerSetThinkTime(scheduler);
    if (scheduler->remainingSeconds<20.0f) scheduler->remainingSeconds=20.0f;
    scheduler->cursor=0;
    scheduler->sourcePolicy=(route->sourceRoadFlags&2u) &&
        (!route->nativePreparedPaths || route->nativePreparedInputVersion>=33u) ? 1:0;
    if(scheduler->sourcePolicy)scheduler->remainingSeconds=0; // source last activation clock, initially zero.
    return scheduler;
}

static float sourceTrafficNow(const TrafficScheduler* scheduler)
{
    return static_cast<float>(scheduler->bindings.clock->worldTimer)*.00025f;
}

static bool sourceTrafficLoadedAt(const TrafficScheduler* scheduler,const Car* reference,const float position[3],float* elevation=nullptr)
{
    const auto* movement=static_cast<const CarMovement*>(reference->movement);
    hp2::ScopedTerrainSurface ground(movement->bindings.environment->contact.terrain);
    terrainImportedBoundaryUpdate(ground.Get(),movement->bindings.state->position,1);
    const float point[4]={position[0],position[1],position[2],1};bool found=false;
    const float height=terrainSurfaceElevationInWindow(ground.Get(),point,nullptr,nullptr,&found);
    if(found && elevation)*elevation=height;
    (void)scheduler;return found;
}

static bool sourceTrafficReferencePath(TrafficScheduler* scheduler,Car* reference,TrackSourcePathState& path)
{
    (void)scheduler;
    return carDriverSourcePath(reference->Driver(),&path)!=0;
}

// The PC population callback borrows a real road station. An expanded native
// pool must not place another active rigid body into the same station. Use
// the actual car footprints, with no guessed lane width or spacing constant.
static bool sourceTrafficSpawnClear(const TrafficScheduler* scheduler,const Car* car,
    const float point[3],const float direction[3])
{
    const auto* shape=Movement(const_cast<Car*>(car))->bindings.ownerMotion->collision->shape;
    const float length=std::hypot(direction[0],direction[1]);if(!(length>0))return false;
    const float ownForward[2]{direction[0]/length,direction[1]/length},ownSide[2]{-ownForward[1],ownForward[0]};
    const float ownHalf[2]{(shape->localMaximum[0]-shape->localMinimum[0])*.5f,
        (shape->localMaximum[1]-shape->localMinimum[1])*.5f};
    const float ownCenter[2]{(shape->localMaximum[0]+shape->localMinimum[0])*.5f,
        (shape->localMaximum[1]+shape->localMinimum[1])*.5f};
    for(int i=0;i<scheduler->bindings.world->totalCars;++i) {
        const auto* other=scheduler->bindings.world->carTable[i];if(!other || other==car)continue;
        const auto* movement=Movement(const_cast<Car*>(other));
        if(!movement->bindings.ownerMotion->actionEnabled)continue;
        const auto* state=movement->bindings.state;const auto* box=movement->bindings.ownerMotion->collision->shape;
        const float vertical=(shape->localMaximum[2]-shape->localMinimum[2]+box->localMaximum[2]-box->localMinimum[2])*.5f;
        if(std::fabs(point[2]-state->position[2])>vertical)continue;
        const float forward[2]{state->orientation[0],state->orientation[1]},side[2]{state->orientation[4],state->orientation[5]};
        const float half[2]{(box->localMaximum[0]-box->localMinimum[0])*.5f,(box->localMaximum[1]-box->localMinimum[1])*.5f};
        const float center[2]{(box->localMaximum[0]+box->localMinimum[0])*.5f,(box->localMaximum[1]+box->localMinimum[1])*.5f};
        float delta[2];for(int k=0;k<2;++k)delta[k]=point[k]+ownForward[k]*ownCenter[0]+ownSide[k]*ownCenter[1]-
            state->position[k]-forward[k]*center[0]-side[k]*center[1];
        bool separate=false;
        for(const auto* axis:{ownForward,ownSide,forward,side}) {
            const float a=std::fabs(axis[0]*ownForward[0]+axis[1]*ownForward[1])*ownHalf[0]+
                std::fabs(axis[0]*ownSide[0]+axis[1]*ownSide[1])*ownHalf[1];
            const float b=std::fabs(axis[0]*forward[0]+axis[1]*forward[1])*half[0]+
                std::fabs(axis[0]*side[0]+axis[1]*side[1])*half[1];
            separate|=std::fabs(delta[0]*axis[0]+delta[1]*axis[1])>a+b;
        }
        if(!separate)return false;
    }
    return true;
}

static bool sourceTrafficActivate(TrafficScheduler* scheduler,Car* car,Car* reference)
{
    auto* driver=car->Driver()->owner.traffic;
    if(!trafficDriverUsesSource(driver) || driver->source.active ||
        sourceTrafficNow(scheduler)<driver->source.inactiveSince+5.0f)return false;
    TrackSourcePathState referencePath;
    if(!sourceTrafficReferencePath(scheduler,reference,referencePath))return false;
    DriverSourcePathView view{};trackSourcePathView(&referencePath,&view);
    DriverSourceRoadSample selected{};TrackSourcePathFrame selectedFrame{};bool found=false;
    const bool source33=referencePath.route->nativePreparedInputVersion>=33u;
    struct Candidate {DriverSourceRoadSample sample;TrackSourcePathFrame frame;};
    std::vector<Candidate> candidates;
    // assign_pursuer_retained (the traffic population callback): original
    // source samples, not a PS2 bank distance, fit rejection or random fallback.
    for(int32_t offset=10;offset<view.length;offset+=10) {
        TrackSourcePathFrame frame;DriverSourceRoadSample sample;
        if(!trackSourcePathLocate(&referencePath,offset,&frame) ||
            referencePath.route->sourceSectionUseCounts[frame.section]>1u)continue;
        if(!trackSourcePathSample(&referencePath,offset,&sample))return false;
        if(!sourceTrafficLoadedAt(scheduler,reference,sample.rawCenter))break;
        selected=sample;selectedFrame=frame;found=true;
        if(source33)candidates.push_back({sample,frame});
    }
    if(!found)return false;
    if(!source33)candidates.push_back({selected,selectedFrame});
    const float fraction=worldRandomFloat(scheduler->bindings.world,1.0f);
    const bool opposing=referencePath.route->nativePreparedInputVersion>=34u ? fraction<=.75f :
        fraction<scheduler->bindings.parameters->opposingTrafficProbability;
    for(auto candidate=candidates.rbegin();candidate!=candidates.rend();++candidate) {
    selected=candidate->sample;selectedFrame=candidate->frame;
    const int32_t direction=selectedFrame.direction*(opposing?-1:1);
    TrackSourcePathState own=referencePath;if(opposing)trackSourcePathReverse(&own);
    if(source33) {
        // The copied human path can already cache a racer shortcut. PC
        // bind_path asks THIS traffic entity's chooser, not the player's.
        own.choose=trackSourcePathTrafficChoose;own.chooseContext=nullptr;
        own.next={-1,-1,0};
    }
    const float heading[3]={selected.tangent[0]*static_cast<float>(direction),selected.tangent[1]*static_cast<float>(direction),0};
    // The selected source half-edge owns its orientation. Refreshing the
    // copied player's current path first could select a different branch.
    if(source33 && !trackSourcePathBind(&own,selectedFrame.section,selectedFrame.node,direction))continue;
    if(!trackSourcePathRefresh(&own,selected.rawCenter,heading,direction) ||
        own.route->sourceSectionUseCounts[own.current.section]!=1u)continue;
    DriverSourceRoadSample ownSample{};
    if(!trackSourcePathSample(&own,0,&ownSample))continue;
    const bool edge15=source33?(direction>0)==(own.route->sourceReflectLegacyY!=0):direction>0;
    const float* edge=edge15?ownSample.boundary15:ownSample.boundary12;
    float point[3];for(int k=0;k<3;++k)point[k]=(ownSample.rawCenter[k]+edge[k])*.5f;
    const auto* referenceGround=Movement(reference)->bindings.environment->contact.terrain;
    if(!source33 && trafficDriverSourceRoadTarget(driver,referenceGround,&ownSample,direction,nullptr,point)<0)return false;
    if(source33) {
        float height;if(!sourceTrafficLoadedAt(scheduler,reference,point,&height))continue;
        point[2]=height;
        if(!sourceTrafficSpawnClear(scheduler,car,point,heading))continue;
    }
    point[2]+=1.0f;
    auto* movement=Movement(car);
    if(source33) {
        // PC sample_ground_entry updates the traffic body's own ground
        // reference BEFORE position_entity. Publishing the borrowed native
        // window after Place was too late for its five terrain/wheel probes.
        auto* ground=movement->bindings.environment->contact.terrain;
        terrainSurfaceReset(ground);ground->importedBoundaryOrdinal=referenceGround->importedBoundaryOrdinal;
        ground->importedBoundaryForward=direction>0;terrainImportedBoundaryUpdate(ground,point,1);
    }
    if(carMovementPlaceAndNotify(movement,car->Driver(),point,vectorAtan2Angle(heading[0],heading[1]),3.0f)!=CAR_MOVEMENT_OK ||
        !trafficDriverSourcePlace(driver,&own,point,direction) || carMovementSetMode(movement,4)!=CAR_MOVEMENT_OK) {
        scheduler->result=WORLD_SERVICES_OWNER_FAILURE;return false;
    }
    // The same source occurrence as the reference owns the new body window.
    auto* ground=movement->bindings.environment->contact.terrain;
    terrainSurfaceReset(ground);ground->importedBoundaryOrdinal=referenceGround->importedBoundaryOrdinal;
    ground->importedBoundaryForward=direction>0;terrainImportedBoundaryUpdate(ground,point,1);
    movement->bindings.ownerMotion->actionEnabled=1;
    carFrameClearDisabledWheels(car->Frame());
    return trafficSchedulerSwitchSkin(scheduler,car)==WORLD_SERVICES_OK;
    }
    return false;
}

static WorldServicesResult sourceTrafficUpdate(TrafficScheduler* scheduler)
{
    const auto& bindings=scheduler->bindings;auto* world=bindings.world;
    for(int32_t index=world->thirdGroupEnd;index<world->totalCars;++index) {
        auto* car=world->carTable[index];auto* driver=car->Driver()->owner.traffic;
        if(!trafficDriverUsesSource(driver))return WORLD_SERVICES_INVALID_BINDING;
        if(!driver->source.active)continue;
        bool loaded=false;
        for(int32_t player=0;player<bindings.players->count;++player) {
            const auto* reference=bindings.players->players[player]->car->bindings.owner;
            loaded|=sourceTrafficLoadedAt(scheduler,reference,Movement(car)->bindings.state->position);
        }
        if(!loaded)trafficDriverSourceDeactivate(driver);
        if(driver->result!=CAR_DRIVER_OK)return WORLD_SERVICES_OWNER_FAILURE;
    }
    // Input34 uses the PC enabled-rule schedule. Earlier source policies
    // retain their recorded native density/pool adaptation.
    const float interval=trafficSchedulerThinkInterval(scheduler);
    const float now=sourceTrafficNow(scheduler);
    if(now<scheduler->remainingSeconds+interval)return WORLD_SERVICES_OK;
    const uint32_t first=worldRandomBounded(world,2u);
    for(uint32_t attempt=0;attempt<2;++attempt) {
        const uint32_t player=(first+attempt)%2u;
        if(player>=static_cast<uint32_t>(bindings.players->count))continue;
        auto* reference=bindings.players->players[player]->car->bindings.owner;
        for(int32_t index=world->thirdGroupEnd;index<world->totalCars;++index)
            if(sourceTrafficActivate(scheduler,world->carTable[index],reference)) {
                scheduler->remainingSeconds=now;return WORLD_SERVICES_OK;
            }
        if(scheduler->result!=WORLD_SERVICES_OK)return scheduler->result;
    }
    return WORLD_SERVICES_OK;
}

// PickRandomPoint PAL2230D0..2231EC. The cumulative counts select one
// authored route/pose; bit15 retries at most101 draws, then keeps the last
// selection exactly as the original does. The World RNG is shared with cops.
CarRecoverySelection trafficSchedulerPickRandomPoint(TrafficScheduler& scheduler,int32_t forward)
{
    const auto& totals=forward?scheduler.forwardTotals:scheduler.reverseTotals;
    const int32_t firstGroup=trackRouteTrafficGroupFirst(scheduler.bindings.road->route,forward);
    hp2::Require(totals.back()!=0,"Traffic direction has no authored road points");
    CarRecoverySelection selected{};
    for(unsigned attempt=0;attempt<101;++attempt) {
        uint32_t point=worldRandomBounded(scheduler.bindings.world,totals.back());
        size_t index=0;while(index<totals.size() && point>=totals[index])++index;
        hp2::Require(index<totals.size(),"Traffic cumulative route counts are invalid");
        if(index)point-=totals[index-1];
        for(size_t i=0;i<scheduler.bindings.road->groupCount;++i) {
            const auto& group=scheduler.bindings.road->groups[i];
            if(group.id==firstGroup+static_cast<int32_t>(index)){selected.group=&group;break;}
        }
        hp2::Require(selected.group && point<static_cast<uint32_t>(selected.group->poseCount),
            "Traffic point does not belong to its authored route");
        selected.pose=&selected.group->poses[point];
        if(selected.pose->flags&0x8000u)break;
    }
    return selected;
}
}

TrafficScheduler* trafficSchedulerCreate(const TrafficSchedulerBindings* bindings,
    const hp2::CarInfoResource* carInfo)
{
    if (!ValidBinding(bindings,carInfo)) return nullptr;
    auto* scheduler=new(std::nothrow) TrafficScheduler{};
    if (!scheduler) return nullptr;
    scheduler->bindings=*bindings;scheduler->carInfo=carInfo;
    return trafficSchedulerInitialize(scheduler);
}

void trafficSchedulerDispose(TrafficScheduler* scheduler)
{
    delete scheduler;
}

// Complete PAL222780..2227DC. Authored traffic totals and owner bindings
// are not copied into the stream; only the two mutable source cells move.
void trafficSchedulerDoSnapshot(TrafficScheduler* scheduler,ReplaySnapshot* snapshot)
{
    replaySnapshotBeginSection(snapshot,nullptr,"TrafficTeleporter");
    if(snapshot->wireFormat==REPLAY_SNAPSHOT_NATIVE && snapshot->nativeStateVersion>=22u) {
        replaySnapshotMoveData(snapshot,&scheduler->sourcePolicy,1,4,0);
        if(scheduler->sourcePolicy<0 || scheduler->sourcePolicy>1 ||
           (scheduler->sourcePolicy && (!(scheduler->bindings.race->route->sourceRoadFlags&2u) ||
               (scheduler->bindings.race->route->nativePreparedPaths && snapshot->nativeStateVersion<33u)))) {
            snapshot->result=REPLAY_SNAPSHOT_UNRESOLVED_REFERENCE;return;
        }
    } else if(snapshot->restoring)scheduler->sourcePolicy=0;
    else if(scheduler->sourcePolicy){snapshot->result=REPLAY_SNAPSHOT_NONCANONICAL_EXTENSION;return;}
    replaySnapshotMoveFloat(snapshot,&scheduler->remainingSeconds);
    replaySnapshotMoveUnsigned(snapshot,&scheduler->cursor,4);
    replaySnapshotEndSection(snapshot);
}

namespace hp2 {
// Complete PlaceNewCar PAL2228E0..222A8C. Allocation owns the real Car
// constructor graph; its caller World::AddTrafficCar adds that same object.
Car* TrafficPlaceNewCar(TrafficScheduler* scheduler,RaceDriverInfo& driver)
{
    Require(scheduler && ValidBinding(&scheduler->bindings,scheduler->carInfo),
        "Traffic placement requires the loaded World/road/race owners");
    TrackRouteLocation coordinate;trackRouteLocationInitialize(&coordinate);
    if(scheduler->sourcePolicy) {
        const auto* route=scheduler->bindings.race->route;int32_t first=-1;
        for(int32_t section=0;section<route->sectionCount;++section)
            if(route->sourceSectionUseCounts[section]==1u){first=section;break;}
        Require(first>=0,"Source traffic population has no cost1 raw section");
        TrackSourcePathState path;trackSourcePathInitialize(&path,route,trackSourcePathTrafficChoose,nullptr);
        Require(trackSourcePathBind(&path,first,0,-1)!=0,"Source traffic allocation path is invalid");
        DriverSourceRoadSample sample{};Require(trackSourcePathSample(&path,0,&sample)!=0,"Source traffic allocation sample is invalid");
        float point[3]={sample.rawCenter[0],sample.rawCenter[1],sample.rawCenter[2]+1.0f};
        const auto& definition=scheduler->carInfo->Car(static_cast<size_t>(driver.appearance.modelCode));
        driver.appearance.skinNumber=static_cast<int8_t>(trafficSchedulerPickRandomSkin(scheduler,definition));
        std::unique_ptr<Car> car(WorldCreateCar(*scheduler->bindings.world,driver,point,
            vectorAtan2Angle(-sample.tangent[0],-sample.tangent[1]),0));
        Require(carMovementSetMode(car->Movement(),0)==CAR_MOVEMENT_OK,"Source traffic inactive mover failed");
        Require(carDriverChange(car->Driver(),car.get(),CAR_DRIVER_TRAFFIC)==CAR_DRIVER_OK,"Source traffic controller failed");
        car->Driver()->owner.traffic->source.path=path;
        car->Movement()->bindings.ownerMotion->actionEnabled=0;
        return car.release();
    }
    const int32_t forward=trafficSchedulerForwardsOrBackwards(scheduler);
    if(authoredTrafficFlow(scheduler->bindings.road)) {
        if(!(forward?scheduler->forwardTotals:scheduler->reverseTotals).back())return nullptr;
    } else if(!scheduler->forwardTotals.back() || !scheduler->reverseTotals.back())return nullptr;
    const auto& definition=scheduler->carInfo->Car(static_cast<size_t>(driver.appearance.modelCode));
    scheduler->result=WORLD_SERVICES_OK;
    for(unsigned attempt=0;attempt<100;++attempt) {
        const auto selected=trafficSchedulerPickRandomPoint(*scheduler,forward);
        CarRecoveryPose projected{};
        const int lane=trafficSchedulerAuthoredLanePose(selected,scheduler->bindings.race->route,definition,driver.driverNumber,projected);
        const CarRecoverySelection placement{selected.group,lane>=0?&projected:selected.pose};
        if(!trafficSchedulerCanPlaceCar(scheduler,&placement,nullptr,1) ||
            !trafficSchedulerFitsRestoredVehicle(*scheduler,*placement.pose,definition)) {
            Require(scheduler->result==WORLD_SERVICES_OK,"Traffic placement owner failed");
            continue;
        }
        trackRouteUpdateLocation(scheduler->bindings.race->route,&coordinate,placement.pose->position);
        const uint16_t heading=vectorAtan2Angle(selected.pose->direction[0],selected.pose->direction[1]);
        const float position[3]={placement.pose->position[0],placement.pose->position[1],placement.pose->position[2]};
        driver.appearance.skinNumber=static_cast<int8_t>(trafficSchedulerPickRandomSkin(scheduler,definition));
        std::unique_ptr<Car> car(WorldCreateCar(*scheduler->bindings.world,driver,position,heading,
            selected.pose->routeDistance));
        Require(carMovementSetMode(car->Movement(),0)==CAR_MOVEMENT_OK,"Traffic NullMover initialization failed");
        Require(carDriverChange(car->Driver(),car.get(),CAR_DRIVER_TRAFFIC)==CAR_DRIVER_OK,
            "Traffic controller construction failed");
        auto* traffic=car->Driver()->owner.traffic;
        auto& controller=traffic->base;
        if(scheduler->bindings.race->route->sourceRoadFlags&1u)
            trafficDriverSetDirection(traffic,trackRouteTrafficGroupForward(scheduler->bindings.road->route,selected.group->id));
        driverAISetRoad(&controller,selected.group,selected.pose);
        if(lane>=0 && controller.result==CAR_DRIVER_OK) {
            trafficDriverSetAuthoredRoadSelector(traffic,lane%2+1);
            trafficDriverResetAfterPlacement(traffic);
        }
        if(hp2::IsRestoredTrafficModel(scheduler->carInfo->OriginalModel(static_cast<std::size_t>(definition.modelCode))) && controller.result!=CAR_DRIVER_OK)continue;
        car->Movement()->bindings.ownerMotion->actionEnabled=0;
        return car.release();
    }
    return nullptr;
}
}

WorldServicesResult trafficSchedulerUpdate(TrafficScheduler* scheduler,float elapsed)
{
    if (!scheduler || !ValidBinding(&scheduler->bindings,scheduler->carInfo)) return WORLD_SERVICES_INVALID_BINDING;
    auto& bindings=scheduler->bindings;World* world=bindings.world;
    scheduler->result=WORLD_SERVICES_OK;
    if(scheduler->sourcePolicy) {
        const bool pcRules=bindings.race->route->nativePreparedInputVersion>=34u;
        if((!pcRules && bindings.parameters->trafficDensity<=0) || bindings.race->state!=4 || !bindings.players->count)return WORLD_SERVICES_OK;
        if(world->thirdGroupEnd<0 || world->thirdGroupEnd>world->totalCars || world->totalCars>WORLD_MAX_CARS || bindings.players->count>2)
            return WORLD_SERVICES_INVALID_BINDING;
        return sourceTrafficUpdate(scheduler);
    }
    // A prepared imported road uses the native six-car roster at every
    // nonzero FRED density. The PAL <.4 gate otherwise disables recycling
    // entirely at the actual Low setting (.33), unlike the prior source
    // lifecycle. Keep PAL/old recording admission unchanged. Native26 is
    // still private; its real replay owner carries this behavior version.
    const bool preparedDensity=preparedTrafficLifecycle(*scheduler);
    const bool densityDisabled=preparedDensity?bindings.parameters->trafficDensity<=0.0f:
        bindings.parameters->trafficDensity<0.4000000059604645f;
    if (densityDisabled ||
        world->totalCars==world->thirdGroupEnd || bindings.race->state!=4 || !bindings.players->count)
        return WORLD_SERVICES_OK;
    if (world->thirdGroupEnd<0 || world->thirdGroupEnd>world->totalCars || world->totalCars>WORLD_MAX_CARS ||
        bindings.players->count<0 || bindings.players->count>2)
        return scheduler->result=WORLD_SERVICES_INVALID_BINDING;
    scheduler->remainingSeconds-=elapsed;
    if (0.0f<scheduler->remainingSeconds) return WORLD_SERVICES_OK;
    trafficSchedulerSetThinkTime(scheduler);
    const uint32_t trafficCount=static_cast<uint32_t>(world->totalCars-world->thirdGroupEnd);
    if (scheduler->cursor>=trafficCount) return scheduler->result=WORLD_SERVICES_INVALID_BINDING;
    uint32_t index=scheduler->cursor;
    for (;;) {
        ++index;if (index>=trafficCount) index=0;
        Car* car=world->carTable[world->thirdGroupEnd+index];
        if (!car || !car->movement || !car->driverInfo)
            return scheduler->result=WORLD_SERVICES_INVALID_BINDING;
        const auto* movement=Movement(car);
        // Stock restored BUS retains its earlier visible-relocation guard.
        // Imported traffic now borrows the target player's source window
        // and validates the whole vehicle before activation, including BUS.
        constexpr int32_t busModelCode=52;
        if (((bindings.race->route->sourceRoadFlags&1u) ||
             scheduler->carInfo->OriginalModel(static_cast<std::size_t>(movement->info.modelCode))!=busModelCode) &&
            !trafficSchedulerCheckVisibility(scheduler,movement->routeLocation.distance)) {
            const auto result=trafficSchedulerTryTeleportCar(scheduler,car);
            scheduler->cursor=index;
            return result;
        }
        if (index==scheduler->cursor) {scheduler->cursor=index;return WORLD_SERVICES_OK;}
    }
}
