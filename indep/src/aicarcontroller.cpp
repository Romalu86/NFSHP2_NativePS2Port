#include "indep/inc/AICarController.hpp"
#include "indep/inc/AIPlan.hpp"
#include "indep/inc/TrackRoute.hpp"
#include "indep/inc/TrafficDriver.hpp"
#include "indep/inc/World.hpp"
#include "indep/inc/CarDriver.hpp"
#include "indep/inc/Player.hpp"
#include "indep/inc/Flags.hpp"
#include "indep/inc/Replay.hpp"
#include "indep/inc/RaceCoordinator.hpp"
#include "indep/inc/RaceCoordinator.hpp"
#include <stdlib.h>
#include <string.h>
#include "indep/inc/CarCollisionDetect.hpp"
#include "indep/inc/DrivingLocation.hpp"
#include "indep/inc/eMath.hpp"
#include "bware/inc/bMath.hpp"
#include "bware/inc/bWare.hpp"
#include <math.h>
#include <cmath>
#include <cstdio>
#include <array>
#include <limits>
#include <algorithm>

namespace {
int32_t sourceAIChosenSection(void* context,const TrackSourcePathState* path,
    const int32_t* candidates,int32_t count,int32_t endpoint)
{
    const auto* driver=static_cast<const DriverAIBase*>(context);
    const auto contains=[&](int32_t section) {
        return std::find(candidates,candidates+count,section)!=candidates+count;
    };
    // A published native command is the selected route, including a passing
    // action's branch. Reading it must never consume another random choice.
    if(driver->controls)for(int32_t i=0;i<driver->controls->command.count;++i) {
        const auto* group=driver->controls->command.points[i].road.group;
        if(group && group->category==0 && contains(group->id))return group->id;
    }
    const auto* registry=driver->physics.movement->bindings.recoveryPoints;
    const CarRecoveryGroup* current=nullptr;
    for(size_t i=0;i<registry->groupCount;++i)if(registry->groups[i].category==0 &&
        registry->groups[i].id==path->current.section){current=&registry->groups[i];break;}
    int32_t mandatory=-1;
    if(current)for(int32_t i=0;i<current->poseCount;++i) {
        const auto* pose=&current->poses[i];if((pose->flags&255u)==255u)continue;
        const auto* link=carRecoveryPointConnection(registry,pose);
        if(!link || !contains(link->groupId) || (link->flags&8u))continue;
        const int32_t id=static_cast<int32_t>(link-registry->connections);
        const auto optionalKind=registry->route->nativePreparedPaths && registry->route->nativePreparedInputVersion>=58u?0u:1u;
        if((link->flags&7u)==optionalKind)for(const auto& choice:driver->connectionChoices)
            if(choice.active && choice.accepted && choice.connectionIndex==id)return link->groupId;
        if((link->flags&7u)==2u)mandatory=link->groupId;
    }
    return mandatory>=0?mandatory:trackSourcePathLeastChoose(nullptr,path,candidates,count,endpoint);
}
}

int32_t driverAISourcePathUpdate(DriverAIBase* driver)
{
    if(!driver || driver->kind!=CAR_DRIVER_AI || !driver->physics.movement)return 0;
    const auto* movement=driver->physics.movement;const auto* route=movement->bindings.route;
    const bool prepared=route && route->nativePreparedPaths && route->nativePreparedInputVersion>=58u;
    if(!driver->sourcePolicy && !prepared)return 0;
    const auto* group=driver->currentRoad->group;const auto* pose=driver->currentRoad->recovery.recoveryPose;
    if(!group || group->category!=0 || group->id<0 || group->id>=route->sectionCount)return 0;
    const int32_t owned=carRecoveryOwnedPoseIndex(group,pose);if(owned<0)return 0;
    auto& path=driver->sourcePath;
    if(path.route!=route)trackSourcePathInitialize(&path,route,sourceAIChosenSection,driver);
    path.choose=sourceAIChosenSection;path.chooseContext=driver;
    if(path.current.section!=group->id || !path.current.direction) {
        // A raw AIP node is not a native recovery-pose index: both original
        // decision poses and native23 ground subdivisions add native poses.
        // Bind the selected section, then locate its actual source sample
        // from the car position without changing the native branch choice.
        if(!trackSourcePathBind(&path,group->id,0,1))return 0;
    }
    if(!trackSourcePathUpdateSample(&path,movement->bindings.state->position))return 0;
    if(prepared && driver->previousGroupId>=0 && driver->previousGroupId!=group->id &&
       driver->previousGroupId<route->sectionCount) {
        // Derive incoming history from the actual native road transition,
        // never from an arbitrary other section sharing the nearest point.
        const int incoming=route->sourceSectionEndpoints[group->id*2];
        const auto* previousEnds=route->sourceSectionEndpoints+driver->previousGroupId*2;
        const int count=route->sections[driver->previousGroupId].nodeCount;
        if(previousEnds[1]==incoming)path.previous={driver->previousGroupId,count-1,1};
        else if(previousEnds[0]==incoming)path.previous={driver->previousGroupId,0,-1};
    }
    const int32_t endpoint=route->sourceSectionEndpoints[group->id*2+1];
    const auto& vertex=route->sourceEndpoints[endpoint];int32_t candidates[8],count=0;
    for(int32_t i=0;i<vertex.count;++i)if(vertex.sections[i]!=group->id)candidates[count++]=vertex.sections[i];
    const int32_t selected=sourceAIChosenSection(driver,&path,candidates,count,endpoint);
    if(selected>=0) {
        const auto* ends=route->sourceSectionEndpoints+selected*2;
        const int32_t direction=endpoint!=ends[0] && endpoint==ends[1]?-1:1;
        path.next={selected,direction>0?0:route->sections[selected].nodeCount-1,direction};
    }
    return 1;
}

void driverAIRoadInitialize(DriverAIRoadState* road,CarDriverKind kind)
{
    road->group=NULL;
    road->recovery.profile=(int32_t)kind;
    road->recovery.recoveryPose=NULL;
    road->recovery.recoveryDelay=0.0f;
    road->recovery.previousSpeed=0.0f;
    road->lane=-1;
    road->selectedTicks=0;
}

void driverPerceptionInitialize(DriverAIPerception* perception)
{
    perception->count=0;
    perception->lateralExtent=0.0f;
    perception->forwardExtent=0.0f;
}

void driverPerceptionReset(DriverAIPerception* perception,CarDriverKind kind)
{
    driverPerceptionInitialize(perception);
    driverAIRoadInitialize(&perception->road,kind);
    driverAIGoalInitialize(&perception->goal);
}

int32_t driverPerceptionFindIndex(const DriverAIPerception* perception,const CarMovement* movement)
{
    for(int32_t index=0;index<perception->count;++index)
        if(perception->neighbors[index].movement==movement)return index;
    return -1;
}

DriverAINeighbor* driverPerceptionFind(DriverAIPerception* perception,const CarMovement* movement)
{
    const int32_t index=driverPerceptionFindIndex(perception,movement);
    return index==-1?NULL:&perception->neighbors[index];
}

DriverAINeighbor* driverPerceptionPrevious(DriverAIPerception* perception,const CarMovement* movement)
{
    const int32_t index=driverPerceptionFindIndex(perception,movement);
    return index<=0?NULL:&perception->neighbors[index-1];
}


float driverAILateralExcess(const DriverAIBase* driver)
{
    const DriverAIRoadState* road=driver->currentRoad;
    if(driverAIRoadEmpty(road))return 0.0f;
    const CarRecoveryPose* pose=road->recovery.recoveryPose;
    const float* point=driver->physics.movement->bindings.state->position;
    const float x=point[0]-pose->position[0];
    const float y=point[1]-pose->position[1];
    const float first=x*pose->direction[1];
    const float second=y*pose->direction[0];
    const float across=first-second;
    if(0.0f<across)return across-pose->halfWidths[1];
    return -(across+pose->halfWidths[0]);
}

int32_t driverAIGoalUsesTarget(int32_t kind)
{
    return kind==5||kind==6;
}
/* PAL193780 and its actual BaseDriver1C0160 effect. This resets performance
 * scaling and enables the same pace owner; grip override is independent. */
void driverAIReleaseBoost(DriverAIBase* driver)
{
    if (!driver) return;
    CarMovement* movement = driver->physics.movement;
    if (movement) {
        if (!movement->bindings.state) {
            driver->result = CAR_DRIVER_INVALID_BINDING;
            return;
        }
        carControllerReleaseBoost(&driver->controller);
    }
    driver->paceEnabled = 1;
}

/* PAL193758 invokes the exact base ForceBoost1C0140, then disables the
 * same AI pace owner. This is vt+64, distinct from ForceToPullOver. */
void driverAIForceBoost(DriverAIBase* driver, float performanceScale)
{
    if (!driver) return;
    CarMovement* movement = driver->physics.movement;
    if (movement) {
        if (!movement->bindings.state) {
            driver->result = CAR_DRIVER_INVALID_BINDING;
            return;
        }
        carControllerForceBoost(&driver->controller,performanceScale);
    }
    driver->paceEnabled = 0;
}

CarDriverResult driverAIInitialize(DriverAIBase* driver,CarMovement* movement,
    const DriverPhysicsVehicle* physics,DriverAIEnvironment* environment,AIControls* controls,
    CarDriverKind kind)
{
    if (!driver || !movement || !physics || physics->movement!=movement || !physics->tuning ||
        !environment || !environment->simulation || !environment->simulation->world ||
        !movement->bindings.owner || !movement->bindings.recoveryPoints ||
        !movement->bindings.recoveryPoints->connections || !movement->bindings.recoveryPoints->connectionCount ||
        !controls || (kind!=CAR_DRIVER_AI && kind!=CAR_DRIVER_TRAFFIC))
        return CAR_DRIVER_INVALID_BINDING;
    const auto* route=movement->bindings.route;const auto* info=movement->bindings.owner->driverInfo;
    if(kind==CAR_DRIVER_AI && route && (route->sourceRoadFlags&2u) && route->nativePreparedPaths &&
        route->nativePreparedInputVersion>=59u && info && info->driverClass==2 &&
        (!info->nativePCNavigationProfile || !info->nativePCNavigationSkill ||
         raceDriverPCNavigationSkill(info->nativePCNavigationProfile)!=info->nativePCNavigationSkill))
        return CAR_DRIVER_INVALID_BINDING;
    memset(driver,0,sizeof(*driver));
    carControllerInitialize(&driver->controller,movement->bindings.owner);
    driver->physics=*physics;driver->environment=environment;driver->controls=controls;driver->kind=kind;
    driver->perception.movement=movement;driverPerceptionReset(&driver->perception,kind);
    driver->currentRoad=&driver->perception.road;driver->currentGoal=&driver->perception.goal;
    driver->activePerception=&driver->perception;
    driver->previousGroupId=-1;driver->thinkDelay=(float)(int16_t)movement->bindings.owner->tableIndex*-.007142857648432255f;
    driver->actionCode=11;driver->progressSampleTicks=6000;driver->stopDelaySeconds=10000000;
    driver->waitMoving=1;driver->selectedConnectionIndex=-1;driver->paceEnabled=1;
    if(kind==CAR_DRIVER_AI && (movement->bindings.route->sourceRoadFlags&2u) &&
       !movement->bindings.route->nativePreparedPaths) {
        driver->sourcePolicy=1;
        trackSourcePathInitialize(&driver->sourcePath,movement->bindings.route,sourceAIChosenSection,driver);
    }
    if (!driverHistoryInitialize(&driver->progressHistory,10))
        return driver->result=CAR_DRIVER_ALLOCATION_FAILURE;
    // Final190303..19032C allocates the distinct named DeltaLineSPeed
    // Average for replay. It owns five samples, not a copy of progressHistory.
    if (!driverHistoryInitialize(&driver->deltaLineSpeedHistory,5)) {
        driverHistoryDispose(&driver->progressHistory);
        return driver->result=CAR_DRIVER_ALLOCATION_FAILURE;
    }
    driverAIConnectionsClear(driver);
    driver->nextConnectionIndex=(int32_t)carRecoveryConnectionAtDistance(
        movement->bindings.recoveryPoints,movement->routeLocation.distance);
    if(kind==CAR_DRIVER_AI && movement->bindings.route->nativePreparedPaths){
        driver->preparedRoadSpeeds=driverPreparedRoadSpeedsCreate(physics);
        if(!driver->preparedRoadSpeeds)return driver->result=CAR_DRIVER_ALLOCATION_FAILURE;
    }
    movement->bindings.driver=&driver->currentRoad->recovery;
    return driver->result=CAR_DRIVER_OK;
}

void driverAIDispose(DriverAIBase* driver)
{
    driverPreparedRoadSpeedsDispose(driver->preparedRoadSpeeds);driver->preparedRoadSpeeds=nullptr;
    free(driver->action);driver->action=NULL;
    driverHistoryDispose(&driver->progressHistory);
    driverHistoryDispose(&driver->deltaLineSpeedHistory);
}

void driverAIBindBelt(DriverAIBase* driver)
{
    BeltMoverBindings* binding=&driver->beltBindings;
    binding->command=&driver->controls->command;binding->vehicle=&driver->physics;
    binding->targetSpeed=&driver->controls->targetSpeed;binding->targetDuration=&driver->controls->targetDuration;
    binding->replanDelayTicks=&driver->replanDelayTicks;binding->world=driver->environment->simulation->world;
    driver->physics.movement->bindings.belt=binding;
}

void driverAIResetAfterPlacement(DriverAIBase* driver)
{
    const CarMovement* movement=driver->physics.movement;
    driver->thinkDelay=(float)(int16_t)movement->bindings.owner->tableIndex*-.007142857648432255f;
    // The source clears this separate replay vector after placement.
    memset(driver->retainedSnapshotPoint,0,sizeof(driver->retainedSnapshotPoint));
    aiControlsClearAngleFilters(driver->controls);
    driverAIConnectionsClear(driver);
    driver->nextConnectionIndex=(int32_t)carRecoveryConnectionAtDistance(
        movement->bindings.recoveryPoints,movement->routeLocation.distance);
}

DriverAIAction* driverAISelectAction(DriverAIBase* driver)
{
    DriverAIAction* candidate=NULL;
    if(driver->kind==CAR_DRIVER_AI)candidate=aiDriverCreateAction(driver->owner.ai,driver->actionCode);
    else if(driver->kind!=CAR_DRIVER_TRAFFIC){driver->result=CAR_DRIVER_INVALID_BINDING;return NULL;}
    /* Traffic inherits the original empty factory. Its cruise action is
     * installed by its actual placement/reset operation. */
    if(driver->actionCode!=11){driver->actionCode=11;return candidate;}
    if(candidate&&driver->action&&driver->action->priority<candidate->priority)return candidate;
    free(candidate);
    return NULL;
}
#include "indep/inc/Replay.hpp"
#include "indep/inc/DrivingChoice.hpp"
#include "bware/inc/bWare.hpp"
// Full PAL193EA0..193EFC, DrivingInformation::DoSnapshot. Nearby-car
// results are transient and are cleared on both record and restore.
void driverPerceptionSnapshot(DriverAIPerception* perception,const CarRecoveryPointRegistry* registry,
    const World* world,ReplaySnapshot* snapshot)
{
    if(snapshot->recording||snapshot->restoring) {
        perception->count=0;
        perception->lateralExtent=0;
        perception->forwardExtent=0;
    }
    driverAIRoadSnapshot(&perception->road,registry,snapshot);
    driverAIGoalSnapshot(&perception->goal,world,snapshot);
}

// Full PAL190438..190670, including the final connection index and timer.
// Native packing below is the exact original connection-word format; it
// does not serialize host pointers or padding from the typed native records.
void driverAISnapshot(DriverAIBase* driver,ReplaySnapshot* snapshot)
{
    const auto* registry=driver->physics.movement->bindings.recoveryPoints;
    World* world=driver->environment->simulation->world;
    replaySnapshotBeginSection(snapshot,nullptr,"AICarController");
    carControllerSnapshot(driver->physics.movement,snapshot);
    driverPerceptionSnapshot(&driver->perception,registry,world,snapshot);
    replaySnapshotMoveData(snapshot,&driver->actionCode,1,-1,0);
    // PCRv2 admits real traffic groups128..254. Keep the original signed
    // byte for stock/older recordings; native21 declares this wider owner.
    const bool widePreviousGroup=registry && registry->route && (registry->route->sourceRoadFlags&16u) &&
        snapshot->wireFormat==REPLAY_SNAPSHOT_NATIVE && snapshot->nativeStateVersion>=21u;
    replaySnapshotMoveInteger(snapshot,&driver->previousGroupId,widePreviousGroup?2:1);
    if(widePreviousGroup && snapshot->result==REPLAY_SNAPSHOT_OK &&
       (driver->previousGroupId < -1 || driver->previousGroupId>254))
        snapshot->result=REPLAY_SNAPSHOT_INVALID_TRANSFER;
    replaySnapshotMoveFloat(snapshot,&driver->thinkDelay);
    driverAIActionSnapshot(driver,snapshot);
    replaySnapshotMoveData(snapshot,&driver->speedOffsetSampleTicks,4,-1,0);
    replaySnapshotMoveInteger(snapshot,&driver->speedSamplePointOffset,4);
    Car* planning=driver->planningTarget?driver->planningTarget->bindings.owner:nullptr;
    worldSnapshotCarPointer(world,snapshot,&planning);
    if(snapshot->restoring)driver->planningTarget=planning?planning->Movement():nullptr;
    replaySnapshotMoveData(snapshot,&driver->performanceSampleTicks,4,-1,0);
    replaySnapshotMoveData(snapshot,&driver->replanDelayTicks,4,-1,0);
    replaySnapshotMoveData(snapshot,&driver->restoreModeDelayTicks,4,-1,0);
    replaySnapshotMoveData(snapshot,&driver->progressSampleTicks,4,-1,0);
    driverHistorySnapshot(&driver->progressHistory,snapshot);
    driverHistorySnapshot(&driver->deltaLineSpeedHistory,snapshot);
    replaySnapshotMoveData(snapshot,driver->retainedSnapshotPoint,16,-1,0);
    worldSnapshotCarPointer(world,snapshot,&driver->retainedSnapshotTarget);
    replaySnapshotMoveData(snapshot,&driver->linkedPlayerRemainingTicks,4,-1,0);
    replaySnapshotMoveData(snapshot,&driver->linkedPlayerCooldownTicks,4,-1,0);
    replaySnapshotMoveInteger(snapshot,&driver->retainedSnapshotCounter,4);
    replaySnapshotMoveFloat(snapshot,&driver->retainedSnapshotScalar);
    replaySnapshotMoveFloat(snapshot,&driver->stopDelaySeconds);
    // These live waiting-phase cells have no equivalent storage in the
    // retained PC action object. A rewind must not inherit their future
    // timeout or moving/stopped phase from the end of a long race.
    if(snapshot->wireFormat==REPLAY_SNAPSHOT_NATIVE && snapshot->nativeStateVersion>=14) {
        replaySnapshotMoveInteger(snapshot,&driver->waitIntervalTicks,4);
        replaySnapshotMoveInteger(snapshot,&driver->waitStartTicks,4);
        replaySnapshotMoveInteger(snapshot,&driver->waitMoving,4);
    }
    int8_t playerNumber=driver->pacePlayer?static_cast<int8_t>(driver->pacePlayer->movement.seat):-1;
    replaySnapshotMoveData(snapshot,&playerNumber,1,1,1);
    if(snapshot->restoring) {
        auto* players=driver->environment->simulation->players;
        hp2::Require(playerNumber<2&&playerNumber>=-1,
            "AICarController snapshot player number");
        if(playerNumber>=0)hp2::Require(players&&players->playersByNumber[playerNumber],
            "AICarController snapshot player is not live");
        driver->pacePlayer=playerNumber<0?nullptr:players->playersByNumber[playerNumber];
    }
    replaySnapshotMoveInteger(snapshot,&driver->nextConnectionIndex,4);
    replaySnapshotMoveData(snapshot,&driver->paceEnabled,1,4,0);
    uint32_t connections[8];
    for(int index=0;index<8;++index) {
        const auto& entry=driver->connectionChoices[index];
        connections[index]=(static_cast<uint32_t>(entry.active)&1u)|
            ((static_cast<uint32_t>(entry.accepted)&1u)<<1)|
            ((static_cast<uint32_t>(entry.lane)&63u)<<2)|
            (static_cast<uint32_t>(entry.connectionIndex)<<8)|
            (static_cast<uint32_t>(entry.snapshotReservedBits)<<16);
    }
    replaySnapshotMoveData(snapshot,connections,32,-1,0);
    if(snapshot->restoring)for(int index=0;index<8;++index) {
        auto& entry=driver->connectionChoices[index];const uint32_t value=connections[index];
        entry.active=value&1;entry.accepted=(value>>1)&1;entry.lane=(value>>2)&63;
        entry.connectionIndex=static_cast<uint8_t>(value>>8);
        entry.snapshotReservedBits=static_cast<uint16_t>(value>>16);
    }
    replaySnapshotMoveInteger(snapshot,&driver->selectedConnectionIndex,4);
    replaySnapshotMoveData(snapshot,&driver->connectionDelayTicks,4,-1,0);
    replaySnapshotMoveData(snapshot,&driver->lastRecoveryActionTicks,4,-1,0);
    if(snapshot->wireFormat==REPLAY_SNAPSHOT_NATIVE && snapshot->nativeStateVersion>=22u) {
        replaySnapshotMoveData(snapshot,&driver->sourcePolicy,1,4,0);
        if(driver->sourcePolicy<0 || driver->sourcePolicy>1 ||
            (driver->sourcePolicy && (driver->kind!=CAR_DRIVER_AI || !(registry->route->sourceRoadFlags&2u) ||
                registry->route->nativePreparedPaths)))
            snapshot->result=REPLAY_SNAPSHOT_UNRESOLVED_REFERENCE;
        if(driver->sourcePolicy) {
            driver->sourcePath.choose=sourceAIChosenSection;driver->sourcePath.chooseContext=driver;
            driver->sourcePath.route=registry->route;trackSourcePathSnapshot(&driver->sourcePath,snapshot);
        }
    } else if(snapshot->restoring)driver->sourcePolicy=0;
    else if(driver->sourcePolicy)snapshot->result=REPLAY_SNAPSHOT_NONCANONICAL_EXTENSION;
    if(snapshot->restoring && driver->kind==CAR_DRIVER_AI && !driver->sourcePolicy &&
       registry->route->nativePreparedPaths && snapshot->nativeStateVersion>=58u) {
        // Prepared navigation borrows a derived PC view; its authoritative
        // road/command/history were restored above. Do not retain a future
        // view across a replay seek or add another serialized path owner.
        trackSourcePathInitialize(&driver->sourcePath,registry->route,sourceAIChosenSection,driver);
    }
    replaySnapshotEndSection(snapshot);
}
#include "indep/inc/CameraMover.hpp"
#include "indep/inc/Race.hpp"
#include "indep/inc/RaceCoordinator.hpp"
// Whole original AICarController pace methods, PAL1928F0/192C78.
// All five existing native definitions moved unchanged; no new state owner.
static CarMovement* entryMovement(DriverAIBase* driver,const RaceCarEntry* entry)
{
    WorldSimulation* simulation=driver->environment->simulation;
    if(!entry||!entry->car){driver->result=CAR_DRIVER_INVALID_BINDING;return NULL;}
    const uint32_t index=entry->car->tableIndex;
    if(!simulation->frames||index>=simulation->frameCount||!simulation->frames[index]){
        driver->result=CAR_DRIVER_INVALID_BINDING;return NULL;
    }
    CarMovement* movement=carFrameMovement(simulation->frames[index]);
    if(!movement||movement->bindings.owner!=entry->car){
        driver->result=CAR_DRIVER_INVALID_BINDING;return NULL;
    }
    return movement;
}

static int32_t validRank(DriverAIBase* driver,const RaceCarEntry* entry)
{
    if(!entry||entry->position<1||entry->position>8){
        driver->result=CAR_DRIVER_INVALID_BINDING;return 0;
    }
    return 1;
}

static CarFramePlayerState* playerAtSeat(const CarFramePlayerRegistry* players,int32_t seat)
{
    for(int32_t index=0;index<players->count;++index)
        if(players->players[index]&&players->players[index]->movement.seat==seat)return players->players[index];
    return NULL;
}

static bool nativeRacePaceDisabled(const DriverAIBase* driver,const RaceParameters* settings)
{
    return settings && driver->kind==CAR_DRIVER_AI && !settings->demoReplay &&
        hp2::applicationNativeGameplay.disableCatchUp;
}

// A bounded, distance-independent PC difficulty supplement. Preserve the
// original pacing value and PAL snapshot payload; evaluate the supplement at
// its consumers so repeated frames can never compound the bonus.
float driverAINativeRacePerformanceScale(const DriverAIBase* driver,float authoredScale)
{
    if(!driver ||
        driver->kind!=CAR_DRIVER_AI || !driver->paceEnabled ||
        !driver->action || !driver->action->affectsRacePace ||
        !std::isfinite(authoredScale) || authoredScale<=0.0f)return authoredScale;
    const auto* movement=driver->physics.movement;
    if(!movement || movement->bindings.player || !movement->bindings.owner ||
        !movement->bindings.owner->raceEntry)return authoredScale;
    const auto* simulation=driver->environment?driver->environment->simulation:nullptr;
    const auto* services=simulation && simulation->race?simulation->race->services:nullptr;
    const auto* settings=services?services->settings:nullptr;
    if(!settings || !services->session || settings->mode<=0)return authoredScale;
    const auto state=services->session->state;
    bool stronger=false;
    if(state==RC_STATE_RACE_IN_PROGRESS)stronger=hp2::applicationNativeGameplay.strongerOpponents;
    else if(state==RC_STATE_INSTANT_REPLAY || state==RC_STATE_AUTO_REPLAY ||
        state==RC_STATE_POST_RACE || state==RC_STATE_REPLAY_DEMO) {
        // Playback must simulate the same rule as the captured race, even if
        // the launcher's current preference differs. PAL/older REC default off.
        const auto* replay=simulation->replay?simulation->replay->manager:nullptr;
        stronger=replay && replay->nativeStrongerOpponents!=0;
    }
    if(!stronger)return authoredScale;
    // Add at most eight percentage points, tapering the supplement to zero
    // at 1.15. Existing stronger authored/scripted gains are never increased.
    const float ceiling=authoredScale>1.15f?authoredScale:1.15f;
    const float adjusted=authoredScale+0.08f;
    return adjusted<ceiling?adjusted:ceiling;
}

void driverAICompareRacePace(DriverAIBase* driver,const RaceCarEntry* own,
    const RaceCarEntry* player,float* positionResponse,float* speedResponse)
{
    *positionResponse=0.0f;
    *speedResponse=0.0f;
    const WorldSimulation* simulation=driver->environment->simulation;
    const RaceParameters* settings=simulation->race->services->settings;
    if(!settings->relativePaceEnabled || nativeRacePaceDisabled(driver,settings))return;
    const DriverBehavior* behavior=driver->environment->behavior;
    const DriverAIPolicy* policy=driver->environment->policy;
    if(!policy||!policy->launch||!behavior){driver->result=CAR_DRIVER_INVALID_BINDING;return;}
    float progress=own->progress-player->progress;
    if(settings->specialPursuit||(policy->launch->skipFrontend&&policy->raceVariantMode)){
        const float shifted=progress+0.5f;
        float whole=truncf(shifted);
        if(shifted<whole)whole=whole-1.0f;
        progress=(shifted-whole)-0.5f;
    }
    const float distance=simulation->race->route->length*progress;
    if(!(distance<=behavior->maximumPaceDistance))return;
    if(!validRank(driver,own)||!validRank(driver,player))return;
    CarMovement* ownMovement=entryMovement(driver,own);
    CarMovement* playerMovement=entryMovement(driver,player);
    if(!ownMovement||!playerMovement)return;
    const KeyedCurve first={behavior->positionResponse,7};
    const KeyedCurve second={behavior->speedResponse,7};
    const float firstValue=keyedCurveEvaluate(&first,distance);
    const float secondValue=keyedCurveEvaluate(&second,distance);
    CarCameraParameterMap mapping;
    carCameraParameterMapInitialize(&mapping,0.0f,firstValue,9.0f,secondValue);
    int32_t profile=driver->physics.movement->bindings.owner->driverInfo->behaviorProfile;
    if(profile<0)profile=0;
    const float profileValue=(float)profile;
    const float response=carCameraParameterMapEvaluate(&mapping,profileValue);
    const float firstDistance=distance*0.009999999776482582f;
    const float scaledDistance=firstDistance*distance;
    const float denominator=scaledDistance+1.0f;
    const float speedDifference=ownMovement->bindings.state->speed-playerMovement->bindings.state->speed;
    const float scaledDifference=speedDifference*-0.004999999888241291f;
    const float correction=finiteRatio(scaledDifference,denominator);
    const float limited=minimumFinite(0.05000000074505806f,
        maximumFinite(correction,-0.05000000074505806f));
    *positionResponse=response+limited;
    const int32_t difference=(int32_t)player->position-(int32_t)own->position;
    const int32_t index=difference>=0?difference+7:difference+8;
    carCameraParameterMapInitialize(&mapping,0.0f,behavior->rankMinimumResponse[index],
        9.0f,behavior->rankMaximumResponse[index]);
    *speedResponse=carCameraParameterMapEvaluate(&mapping,profileValue);
}

void driverAIUpdateRacePace(DriverAIBase* driver)
{
    CarMovement* movement=driver->physics.movement;
    RaceCarEntry* own=movement->bindings.owner->raceEntry;
    WorldSimulation* simulation=driver->environment->simulation;
    // ForceBoost disables the pace owner while a scripted scale is active.
    // Clear scales only while Catch Up owns the output.
    if(!own||!driver->paceEnabled||movement->bindings.player)return;
    const RaceFrameServices* services=simulation&&simulation->race?simulation->race->services:NULL;
    const RaceParameters* settings=services?services->settings:NULL;
    // The Windows preference clears both live pacing contributions before
    // the sampling interval. PAL's authored flag gates only the comparison.
    if(nativeRacePaceDisabled(driver,settings)){
        driver->pacePlayer=NULL;
        movement->bindings.state->performanceScale=1.0f;
        return;
    }
    const DriverBehavior* behavior=driver->environment->behavior;
    const DriverAIPolicy* policy=driver->environment->policy;
    if(!behavior||!policy||!settings||!services->session){
        driver->result=CAR_DRIVER_INVALID_BINDING;return;
    }
    const int32_t now=movement->bindings.environment->clock->worldTimer;
    const int32_t elapsed=(int32_t)((uint32_t)now-(uint32_t)driver->performanceSampleTicks);
    if(!(behavior->performanceIntervalSeconds<
        (float)elapsed*0.0002500000118743628f))return;
    driver->performanceSampleTicks=now;
    driver->pacePlayer=NULL;
    const int32_t affectsPace=driver->action&&driver->action->affectsRacePace!=0;
    const float raceSeconds=(float)simulation->race->elapsedTicks*0.0002500000118743628f;
    float performance=1.0f;
    if(!policy->disableRacePace&&services->session->state!=8&&settings->mode>0){
        if(!affectsPace){movement->bindings.state->performanceScale=performance;return;}
        if(!(raceSeconds<30.0f)){
            CarFramePlayerRegistry* players=simulation->players;
            if(!players){driver->result=CAR_DRIVER_INVALID_BINDING;return;}
            float positionResponse=0.0f,speedResponse=0.0f,contribution=1.0f;
            CarFramePlayerState* selected=NULL;
            if(players->count==1)selected=players->players[0];
            else if(players->count==2){
                CarFramePlayerState* first=playerAtSeat(players,1);
                CarFramePlayerState* second=playerAtSeat(players,0);
                if(!first||!second||!first->car||!second->car){
                    driver->result=CAR_DRIVER_INVALID_BINDING;return;
                }
                RaceCarEntry* firstEntry=first->car->bindings.owner->raceEntry;
                RaceCarEntry* secondEntry=second->car->bindings.owner->raceEntry;
                if(!validRank(driver,own)||!validRank(driver,firstEntry)||!validRank(driver,secondEntry))return;
                if(firstEntry->position<secondEntry->position){
                    CarFramePlayerState* swap=first;first=second;second=swap;
                    RaceCarEntry* entrySwap=firstEntry;firstEntry=secondEntry;secondEntry=entrySwap;
                }
                int32_t pivot=settings->opponentCount/2;
                int32_t threshold=pivot<secondEntry->position?pivot:pivot+1;
                if(!(threshold<firstEntry->position))++threshold;
                selected=threshold<own->position?first:second;
            }
            if(selected){
                if(!selected->car||!selected->car->bindings.owner->raceEntry||
                    (uint32_t)selected->movement.seat>=2u){
                    driver->result=CAR_DRIVER_INVALID_BINDING;return;
                }
                driverAICompareRacePace(driver,own,selected->car->bindings.owner->raceEntry,
                    &positionResponse,&speedResponse);
                if(driver->result!=CAR_DRIVER_OK)return;
                driver->pacePlayer=selected;
                contribution=settings->playerPaceContribution[selected->movement.seat];
            }
            const float base=positionResponse+1.0f;
            const float delta=speedResponse*contribution;
            performance=base+delta;
        }
    }
    if(affectsPace&&driver->pacePlayer){
        int32_t profile=movement->bindings.owner->driverInfo->behaviorProfile;
        if(profile<0)profile=0;
        if(profile>=10){driver->result=CAR_DRIVER_INVALID_BINDING;return;}
        const float limit=behavior->profiles[profile].playerPerformanceLimit;
        if(carFramePlayerExceededSpeedRatio(driver->pacePlayer,limit)){
            RaceCarEntry* entry=driver->pacePlayer->car->bindings.owner->raceEntry;
            if(!validRank(driver,entry))return;
            const float ratio=carFramePlayerAverageSpeedRatio(driver->pacePlayer);
            const float* gains=1.0f<=ratio?behavior->paceAboveOneGains[entry->position-1]:
                behavior->paceBelowOneGains[entry->position-1];
            SampledCurve curve;
            sampledCurveInitialize(&curve,gains,2,0.0f,9.0f);
            const float difference=ratio-1.0f;
            const float gain=sampledCurveEvaluate(&curve,(float)profile);
            const float scaled=difference*gain;
            const float adjusted=scaled+1.0f;
            performance=performance*maximumFinite(adjusted,limit);
        }
    }
    // Non-finite values are never an authored vehicle performance mode.
    // A bad ratio from a malformed road sample or restored replay state
    // must not be fed to the engine, wheel-force and drag multipliers.
    movement->bindings.state->performanceScale=
        std::isfinite(performance) && performance>0.0f ? performance:1.0f;
}

#include "indep/inc/AITickSchedule.hpp"
#include "indep/inc/PsychoDriver.hpp"
#include <limits.h>
static int32_t timerRunning(int32_t ticks)
{
    return ticks!=0&&ticks!=INT32_MAX;
}
static int32_t roadSpeedScale(const DriverBehavior* behavior,int32_t profile,float* scale)
{
    if(profile==-2)*scale=behavior->roadSpeedScaleNegativeTwo;
    else if(profile==-1)*scale=behavior->roadSpeedScaleNegativeOne;
    else if((uint32_t)profile<10u)*scale=behavior->profiles[profile].roadSpeedScale;
    else return 0;
    return 1;
}
static const CarRecoveryPose* speedSamplePose(const DriverAIRoadState* road,int32_t offset)
{
    const CarRecoveryGroup* group=road->group;
    if(!group||!group->poses||!road->recovery.recoveryPose||group->poseCount<=0)return NULL;
    const uintptr_t first=(uintptr_t)group->poses;
    const uintptr_t current=(uintptr_t)road->recovery.recoveryPose;
    if(current<first||(current-first)%sizeof(*group->poses))return NULL;
    const uintptr_t index=(current-first)/sizeof(*group->poses);
    if(index>=(uintptr_t)group->poseCount)return NULL;
    int32_t selected=(int32_t)((uint32_t)index+(uint32_t)offset);
    if(selected<0)selected=0;
    if(group->poseCount-1<selected)selected=group->poseCount-1;
    return &group->poses[selected];
}
void driverAIApplyAction(DriverAIBase* driver)
{
    DriverAIAction* action=driver->action;
    if(!action){driver->result=CAR_DRIVER_INVALID_BINDING;return;}
    aiControlsSetCommand(driver->controls,&action->command);
    driverAIUpdateRacePace(driver);
    if(driver->result!=CAR_DRIVER_OK)return;
    DriverAIRoadState* road=driver->currentRoad;
    float speed=0.0f,duration=0.0f,tolerance=0.0f;
    int32_t enabled=1;
    if(!driverAIRoadEmpty(road)){
        const DriverAIPolicy* policy=driver->environment->policy;
        CarMovement* movement=driver->physics.movement;
        const CarCollisionState* collision=movement->bindings.ownerMotion->collision;
        if(!policy||!collision||!collision->policy){driver->result=CAR_DRIVER_INVALID_BINDING;return;}
        if(policy->fixedRoadSpeed){
            speed=15.0f;tolerance=10.0f;
        }else if(collision->policy->collisionDisabled){
            if((uint32_t)road->lane>=21u){driver->result=CAR_DRIVER_MISSING_ROAD;return;}
            speed=(float)road->recovery.recoveryPose->laneSpeeds[road->lane];
        }else{
            if(!action->useRoadSpeed){
                speed=action->targetSpeed;
                duration=action->targetDuration;
            }else{
                if((uint32_t)road->lane>=21u){driver->result=CAR_DRIVER_MISSING_ROAD;return;}
                const CarRecoveryPointRegistry* registry=movement->bindings.recoveryPoints;
                const DriverBehavior* behavior=driver->environment->behavior;
                const int32_t profile=movement->bindings.owner->driverInfo->behaviorProfile;
                if(driver->selectedConnectionIndex!=-1){
                    if(driver->selectedConnectionIndex<0||
                        (size_t)driver->selectedConnectionIndex>=registry->connectionCount){
                        driver->result=CAR_DRIVER_MISSING_ROAD;return;
                    }
                    const CarRecoveryConnection* connection=&registry->connections[driver->selectedConnectionIndex];
                    const CarRecoveryPose* pose=carRecoveryConnectionPose(registry,connection);
                    if(!pose){driver->result=CAR_DRIVER_MISSING_ROAD;return;}
                    speed=(float)pose->laneSpeeds[road->lane];
                }else if(timerRunning(driver->connectionDelayTicks)) {
                    // PAL uses an unbounded control target during the road
                    // transition and skips drawing a random lane sample.
                    speed=99999.0f;
                }else{
                    if(!behavior){driver->result=CAR_DRIVER_INVALID_BINDING;return;}
                    const int32_t now=movement->bindings.environment->clock->worldTimer;
                    const int32_t elapsed=(int32_t)((uint32_t)now-(uint32_t)driver->speedOffsetSampleTicks);
                    if((uint32_t)profile<10u&&behavior->speedOffsetIntervalSeconds<
                        (float)elapsed*0.0002500000118743628f){
                        const uint32_t range=(uint32_t)behavior->profiles[profile].speedSamplePointRange+1u;
                        const uint32_t sample=worldRandomBounded(driver->environment->simulation->world,range*2u);
                        driver->speedSamplePointOffset=(int32_t)(sample-range);
                        driver->speedOffsetSampleTicks=now;
                    }
                    const CarRecoveryPose* pose=speedSamplePose(road,driver->speedSamplePointOffset);
                    if(!pose){driver->result=CAR_DRIVER_MISSING_ROAD;return;}
                    speed=(float)pose->laneSpeeds[road->lane];
                    if(fabsf(speed)<=0.0010000000474974513f)speed=30.0f;
                    float scale;
                    if(!roadSpeedScale(behavior,profile,&scale)){
                        driver->result=CAR_DRIVER_INVALID_BINDING;return;
                    }
                    speed=speed*scale;
                }
                const WorldSimulation* simulation=driver->environment->simulation;
                if(!simulation->race||!simulation->race->services||!simulation->race->services->settings){
                    driver->result=CAR_DRIVER_INVALID_BINDING;return;
                }
                if(!policy->launch){driver->result=CAR_DRIVER_INVALID_BINDING;return;}
                if(simulation->race->services->settings->specialPursuit||
                    (policy->launch->skipFrontend&&policy->raceVariantMode))speed=speed*0.75f;
                speed=speed*driverAINativeRacePerformanceScale(driver,movement->bindings.state->performanceScale);
            }
            if(action->useRoadSpeed && road->group->sourceDenseGround && driver->kind==CAR_DRIVER_AI &&
               !movement->bindings.route->nativePreparedPaths)
                speed=driverCommandSourceFeasibleSpeed(&driver->controls->command,&driver->physics,speed);
            if(action->useRoadSpeed && driver->preparedRoadSpeeds)
                speed=driverPreparedRoadSpeed(driver->preparedRoadSpeeds,road->group,
                    road->recovery.recoveryPose,road->lane,speed);
            tolerance=action->speedTolerance;
            enabled=action->enabled;
        }
    }
    aiControlsSetTarget(driver->controls,enabled,speed,duration,tolerance);
    driverCommandAdvance(&action->command,NULL,
        driver->physics.movement->bindings.environment->clock->worldTimer,0.0f);
}
#include "Track.hpp"
void driverAIConnectionsClear(DriverAIBase* driver)
{
    for (int index=0;index<8;++index) driver->connectionChoices[index].active=0;
}
void driverAIConnectionsAdvanceCursor(DriverAIBase* driver)
{
    if (!driver || !driver->physics.movement) {
        if(driver)driver->result=CAR_DRIVER_INVALID_BINDING;
        return;
    }
    const CarMovement* movement=driver->physics.movement;
    const CarRecoveryPointRegistry* registry=movement->bindings.recoveryPoints;
    if (!registry || !registry->connections || !registry->connectionCount) {
        driver->result=CAR_DRIVER_MISSING_ROAD;return;
    }
    const float distance=movement->routeLocation.distance;
    // Replay stores this cursor as a plain int. If the referenced route was
    // retired or the snapshot contains an out-of-range index, rebuild from
    // the actual route-distance producer, never index stale memory.
    if (driver->nextConnectionIndex<0 ||
        (size_t)driver->nextConnectionIndex>=registry->connectionCount) {
        driver->nextConnectionIndex=(int32_t)carRecoveryConnectionAtDistance(registry,distance);
    }
    while (registry->connections[driver->nextConnectionIndex].routeDistance<distance) {
        ++driver->nextConnectionIndex;
        if ((size_t)driver->nextConnectionIndex>=registry->connectionCount) {
            driver->nextConnectionIndex=0;break;
        }
    }
}
int32_t driverAIConnectionsFreeSlot(const DriverAIBase* driver)
{
    for (int index=0;index<8;++index) if (!driver->connectionChoices[index].active) return index;
    return -1;
}
void driverAIPointAlongHeading(DriverAIBase* driver)
{
    const VehicleState* state=driver->physics.movement->bindings.state;
    const float cosine=vectorCosineAngle(state->heading);
    const float sine=rotationSineAngle(state->heading);
    const float point[2]={state->position[0]+cosine,state->position[1]+sine};
    aiControlsSetTargetPoint(driver->controls,point);
}
static int32_t currentLane(const DriverAIBase* driver,const DriverAIRoadState* road)
{
    return driverAIRoadEmpty(road) ? driverAILaneForClass(1,driver->physics.routeVehicleClass):road->lane;
}
namespace {
thread_local unsigned connectionSelectionDepth{};
thread_local const DriverAIRoadState* connectionPlanningRoad{};
struct ConnectionSelectionScope {
    ConnectionSelectionScope(){++connectionSelectionDepth;}
    ~ConnectionSelectionScope(){--connectionSelectionDepth;}
};
struct ConnectionPlanningScope {
    const DriverAIRoadState* previous;
    explicit ConnectionPlanningScope(const DriverAIRoadState* road):previous(connectionPlanningRoad){connectionPlanningRoad=road;}
    ~ConnectionPlanningScope(){connectionPlanningRoad=previous;}
};
void connectionCapacityDiagnostic(const DriverAIBase* driver,const CarRecoveryConnection* requested,
    const DriverAIRoadState* road)
{
    const auto* movement=driver->physics.movement;
    const auto* registry=movement->bindings.recoveryPoints;
    if(!(registry->route->sourceRoadFlags&1u))return;
    char detail[768];
    const auto* planning=connectionPlanningRoad;
    const auto* current=driver->currentRoad;
    std::snprintf(detail,sizeof(detail),
        "driver=%d kind=%d request=%d flags=%u target=%u:%u current=%d:%d argument=%d:%d planning=%d:%d depth=%u distance=%.6f route=%p registry=%p",
        movement->bindings.owner->driverInfo->driverNumber,driver->kind,
        carRecoveryOwnedConnectionIndex(registry,requested),static_cast<unsigned>(requested->flags),
        static_cast<unsigned>(requested->groupId),static_cast<unsigned>(requested->poseIndex),
        current&&current->group?current->group->id:-1,current?carRecoveryOwnedPoseIndex(current->group,current->recovery.recoveryPose):-1,
        road&&road->group?road->group->id:-1,road?carRecoveryOwnedPoseIndex(road->group,road->recovery.recoveryPose):-1,
        planning&&planning->group?planning->group->id:-1,planning?carRecoveryOwnedPoseIndex(planning->group,planning->recovery.recoveryPose):-1,
        connectionSelectionDepth,movement->routeLocation.distance,static_cast<const void*>(registry->route),static_cast<const void*>(registry));
    hp2::platform::RecordSessionEvent("ai.connection_capacity",detail);
    std::fprintf(stderr,"CONNECTION_CAPACITY %s\n",detail);
    for(unsigned slot=0;slot<8;++slot) {
        const auto& choice=driver->connectionChoices[slot];
        if(!choice.active || choice.connectionIndex>=registry->connectionCount)continue;
        const auto& connection=registry->connections[choice.connectionIndex];
        const auto* target=carRecoveryConnectionGroup(registry,&connection);
        int fromGroup=-1,fromPose=-1;
        for(size_t g=0;g<registry->groupCount && fromGroup<0;++g)
            for(int p=0;p<registry->groups[g].poseCount;++p)
                if((registry->groups[g].poses[p].flags&255u)==choice.connectionIndex) {
                    fromGroup=registry->groups[g].id;fromPose=p;break;
                }
        std::snprintf(detail,sizeof(detail),"slot=%u index=%u flags=%u accepted=%d lane=%d origin=%d:%d target=%d:%u category=%d distance=%.6f ahead=%.6f",
            slot,static_cast<unsigned>(choice.connectionIndex),static_cast<unsigned>(connection.flags),choice.accepted,choice.lane,
            fromGroup,fromPose,target?target->id:-1,static_cast<unsigned>(connection.poseIndex),target?target->category:-1,
            connection.routeDistance,trackRouteDistanceDifference(registry->route,connection.routeDistance,movement->routeLocation.distance));
        hp2::platform::RecordSessionEvent("ai.connection_capacity_slot",detail);
        std::fprintf(stderr,"CONNECTION_CAPACITY_SLOT %s\n",detail);
    }
}
}
const CarRecoveryConnection* driverAIResolveImportedConnection(const DriverAIBase* driver,
    const CarRecoveryGroup* localGroup,const CarRecoveryConnection* requested,int32_t* lane)
{
    if(!driver || !localGroup || !requested || !lane || driver->kind!=CAR_DRIVER_AI ||
       localGroup->category!=0 || !localGroup->sourceDenseGround || (requested->flags&7u)!=2u || (requested->flags&8u))return requested;
    const auto* movement=driver->physics.movement;const auto* registry=movement->bindings.recoveryPoints;
    const auto* route=movement->bindings.route;
    if(!(route->sourceRoadFlags&2u) || !route->nativePreparedPaths || route->nativePreparedInputVersion<58u ||
       !route->sourceSectionEndpoints || localGroup->id<0 || localGroup->id>=route->sectionCount ||
       requested->groupId>=route->sectionCount || requested->poseIndex!=0)return requested;
    const int endpoint=route->sourceSectionEndpoints[requested->groupId*2];
    if(route->sourceSectionEndpoints[localGroup->id*2+1]!=endpoint)return requested;
    const DriverAIConnectionChoice* memo=nullptr;
    for(const auto& choice:driver->connectionChoices) {
        if(!choice.active || !choice.accepted)continue;
        hp2::Require(choice.connectionIndex<registry->connectionCount,"Selected PC junction memo has a foreign native connection");
        const auto& link=registry->connections[choice.connectionIndex];const auto kind=link.flags&7u;
        if((link.flags&72u) || (kind!=0u && kind!=2u) || link.poseIndex!=0 || link.groupId>=route->sectionCount ||
           route->sourceSectionEndpoints[link.groupId*2]!=endpoint)continue;
        if(!memo || kind==0u)memo=&choice;
    }
    if(!memo)return requested;
    const auto* selected=&registry->connections[memo->connectionIndex];
    // SelectConnection already made/reused this PC choice. Resolving its
    // destination is read-only and must not make another random decision.
    *lane=memo->lane;return selected;
}
int32_t driverAISelectConnection(DriverAIBase* driver,const CarRecoveryConnection* connection,
    int32_t* lane,const DriverAIRoadState* road)
{
    if (!driver || !lane || !driver->physics.movement) {
        if (driver) driver->result=CAR_DRIVER_INVALID_BINDING;
        return 0;
    }
    ConnectionSelectionScope selectionScope;
    const CarMovement* movement=driver->physics.movement;
    const CarRecoveryPointRegistry* registry=movement->bindings.recoveryPoints;
    const int32_t ownedIndex=carRecoveryOwnedConnectionIndex(registry,connection);
    if (ownedIndex<0) {
        driver->result=CAR_DRIVER_MISSING_ROAD;
        return 0;
    }
    const uint8_t index=static_cast<uint8_t>(ownedIndex);
    const int32_t kind=connection->flags&7;
    if ((connection->flags&8) || ((connection->flags&64) && kind!=2)) {
        *lane=currentLane(driver,road);return 0;
    }
    for (int slot=0;slot<8;++slot) {
        const DriverAIConnectionChoice* choice=&driver->connectionChoices[slot];
        if (choice->active && choice->connectionIndex==index) {*lane=choice->lane;return choice->accepted;}
    }
    int32_t importedAccepted=0;
    if(driverAIImportedConnectionChoice(driver,connection,lane,road,currentLane(driver,road),&importedAccepted))
        return importedAccepted;
    const int32_t slot=driverAIConnectionsFreeSlot(driver);
    if (slot<0) {connectionCapacityDiagnostic(driver,connection,road);driver->result=CAR_DRIVER_CAPACITY;return 0;}
    int32_t accepted=kind==2;
    if (kind!=2) {
        const DriverAIEnvironment* environment=driver->environment;
        const RaceFrame* race=environment->simulation->race;
        const int32_t cutoff=environment->scenario->connectionActivationSeconds;
        const int32_t enabled=cutoff==-1 ? !raceFrameConnectionWindowActive(race,movement->bindings.owner,&raceConnectionDefaultTiming):
            (float)cutoff<(float)race->elapsedTicks*.0002500000118743628f;
        if (enabled) {
            if (kind==4) accepted=worldRandomFloat(environment->simulation->world,1)<.5f;
            else if (kind!=5) {
                int32_t profile=movement->bindings.owner->driverInfo->behaviorProfile;
                if (profile<0) profile=0;else if (profile>9) profile=9;
                const float value=worldRandomFloat(environment->simulation->world,1);
                const float* chances=environment->behavior->profiles[profile].connectionCumulativeChances;
                int32_t selection=0;
                if (value<=chances[0]) selection=2;
                else if (value<=chances[1]) selection=1;
                else if (value<=chances[2]) selection=3;
                if (selection==0 || selection==1) accepted=kind==0;
                else if (selection==2) accepted=kind==1;
            }
        }
    }
    const CarRecoveryGroup* group=carRecoveryConnectionGroup(registry,connection);
    const CarRecoveryPose* pose=carRecoveryConnectionPose(registry,connection);
    if (kind!=2) {
        if (accepted) {
            accepted=driverAIChooseLane(driver,group,pose,1,lane,road);
            if (accepted && connection->properties==2) driver->selectedConnectionIndex=index;
        }
        if (!accepted) *lane=road->lane;
    }
    if (accepted && *lane<0) driverAIChooseLane(driver,group,pose,1,lane,road);
    const auto* selectedGroup=carRecoveryConnectionGroup(registry,connection);
    const bool authoredTraffic31=registry->route->nativePreparedInputVersion>=31u &&
        driver->kind==CAR_DRIVER_TRAFFIC && selectedGroup && (selectedGroup->nativeAuthoredTrafficProfiles&4);
    if(authoredTraffic31) {
        if(*lane<0 || *lane>=20 || !(selectedGroup->laneFlags[*lane]&3u))*lane=currentLane(driver,road);
    } else if ((uint32_t)*lane>=2) *lane=currentLane(driver,road);
    DriverAIConnectionChoice* choice=&driver->connectionChoices[slot];
    choice->active=1;choice->accepted=accepted;choice->lane=*lane&63;choice->connectionIndex=index;
    return accepted;
}
static std::array<float,255> sourceConnectionOriginDistances(const DriverAIBase* driver,float horizon)
{
    std::array<float,255> distances;distances.fill(std::numeric_limits<float>::infinity());
    const auto* registry=driver->physics.movement->bindings.recoveryPoints;
    const auto* current=driver->currentRoad;
    if(!current || !current->group || carRecoveryOwnedPoseIndex(current->group,current->recovery.recoveryPose)<0)return distances;
    struct Arrival {const CarRecoveryGroup* group;int pose;float distance;bool closed;};
    // Every arrival is either the actual current pose or a target of one
    // wire connection. The low-byte point format permits255 links, so this
    // exact bound does not grow with a race's elapsed time or car count.
    std::array<Arrival,256> arrivals{};size_t count=0;
    const auto append=[&](const CarRecoveryGroup* group,const CarRecoveryPose* pose,float distance){
        if(!(distance<=horizon) || !group || group->category!=current->group->category)return;
        const int index=carRecoveryOwnedPoseIndex(group,pose);if(index<0)return;
        for(size_t i=0;i<count;++i)if(arrivals[i].group==group && arrivals[i].pose==index){
            if(distance<arrivals[i].distance){arrivals[i].distance=distance;arrivals[i].closed=false;}return;}
        hp2::Require(count<arrivals.size(),"Source road arrivals exceed their actual connection domain");
        arrivals[count++]={group,index,distance,false};
    };
    const auto* state=driver->physics.movement->bindings.state;
    append(current->group,current->recovery.recoveryPose,
        driverCommandDistanceThree(state->position,current->recovery.recoveryPose->position));
    for(;;){
        size_t selected=count;float nearest=std::numeric_limits<float>::infinity();
        for(size_t i=0;i<count;++i)if(!arrivals[i].closed && arrivals[i].distance<nearest){selected=i;nearest=arrivals[i].distance;}
        if(selected==count)break;
        const Arrival arrival=arrivals[selected];arrivals[selected].closed=true;float distance=arrival.distance;
        for(int p=arrival.pose;p<arrival.group->poseCount && distance<=horizon;++p){
            const auto* pose=&arrival.group->poses[p];const unsigned index=pose->flags&255u;
            if(index!=255u && index<registry->connectionCount){
                const auto* connection=&registry->connections[index];const unsigned kind=connection->flags&7u;
                if(!(connection->flags&8u) && (!(connection->flags&64u) || kind==2u)){
                    distances[index]=minimumFinite(distances[index],distance);
                    const auto* target=carRecoveryConnectionPose(registry,connection);
                    const auto* group=carRecoveryConnectionGroup(registry,connection);
                    if(target)append(group,target,distance+driverCommandDistanceThree(pose->position,target->position));
                    if(kind==2u)break;
                }
            }
            distance+=pose->segmentLength;
        }
    }
    return distances;
}
void driverAIConnectionsUpdate(DriverAIBase* driver)
{
    if (!driver || !driver->physics.movement || !driver->physics.movement->bindings.state) {
        if(driver)driver->result=CAR_DRIVER_INVALID_BINDING;
        return;
    }
    const CarMovement* movement=driver->physics.movement;
    const CarRecoveryPointRegistry* registry=movement->bindings.recoveryPoints;
    if (!registry || !registry->route || !registry->connections || !registry->connectionCount) {
        driver->result=CAR_DRIVER_MISSING_ROAD;return;
    }
    const float distance=movement->routeLocation.distance;
    const bool sourceOrigins=(registry->route->sourceRoadFlags&2u)!=0;
    const DriverPhysicsTuning* tuning=driver->physics.tuning ? driver->physics.tuning:&driverPhysicsDefaultTuning;
    const float horizon=minimumFinite(maximumFinite(tuning->planningSeconds*(movement->bindings.state->speed*1.1f),100),250);
    std::array<float,255> originDistances{};
    if(sourceOrigins){
        // No global source countdown can identify a forward branch before
        // an actual road has been acquired. Leave its ordinary refresh owner
        // to publish that road before forecasting any speculative choices.
        if(!driver->currentRoad || driverAIRoadEmpty(driver->currentRoad))return;
        float retainedHorizon=horizon;
        if(driver->controls && driver->controls->command.count){
            DriverCommand retained=driver->controls->command;float point[4];
            driverCommandImportedTrafficPointAtDistance(&retained,movement->bindings.state,
                movement->bindings.environment->clock->worldTimer,0,point);
            const int first=retained.count>=2?retained.closestPoint:0;
            float remaining=driverCommandDistanceThree(retained.points[first].position,
                retained.count>=2?point:movement->bindings.state->position);
            for(int p=first+1;p<retained.count;++p)remaining+=driverCommandDistanceThree(retained.points[p-1].position,retained.points[p].position);
            // Coalescing a source junction can replace its optional record
            // with the entered road's basis. Keep the whole actual forward
            // command extent, not only a surviving low-byte marker at it.
            retainedHorizon=maximumFinite(retainedHorizon,remaining);
        }
        originDistances=sourceConnectionOriginDistances(driver,retainedHorizon);
    }
    const bool opposingSourceTraffic=(registry->route->sourceRoadFlags&1u) &&
        driver->kind==CAR_DRIVER_TRAFFIC && driver->owner.traffic && !driver->owner.traffic->roadBranch;
    const float travelDirection=opposingSourceTraffic?-1.0f:1.0f;
    const auto advanceCursor=[&]() {
        if(opposingSourceTraffic) {
            if(driver->nextConnectionIndex<=0)driver->nextConnectionIndex=static_cast<int32_t>(registry->connectionCount)-1;
            else --driver->nextConnectionIndex;
        } else {
            ++driver->nextConnectionIndex;
            if(static_cast<size_t>(driver->nextConnectionIndex)>=registry->connectionCount)driver->nextConnectionIndex=0;
        }
    };
    const auto ownsConnection=[&](const CarRecoveryConnection* connection) {
        if(!(registry->route->sourceRoadFlags&1u))return true;
        const auto* target=carRecoveryConnectionGroup(registry,connection);
        // Invalid links still reach the normal binding guard. The imported
        // source graph has independent racer and directional traffic copies;
        // a driver cannot reach another copy through its authored links.
        if(!target)return true;
        if(driver->kind!=CAR_DRIVER_TRAFFIC)return target->category!=1;
        if(registry->route->nativePreparedInputVersion==31u && driver->currentRoad && driver->currentRoad->group &&
            (driver->currentRoad->group->nativeAuthoredTrafficProfiles&4)) {
            const int index=carRecoveryOwnedConnectionIndex(registry,connection);
            return target->category==1 && (target->nativeAuthoredTrafficProfiles&4) &&
                !(target->nativeAuthoredTrafficProfiles&2) && index>=0 && std::isfinite(originDistances[index]);
        }
        int32_t first,last;trafficDriverGetRouteNumbersToUse(driver->owner.traffic,&first,&last);
        return target->category==1 && target->id>=first && target->id<=last;
    };
    if (driver->nextConnectionIndex<0 ||
        (size_t)driver->nextConnectionIndex>=registry->connectionCount)
        driver->nextConnectionIndex=(int32_t)carRecoveryConnectionAtDistance(registry,distance);
    if(opposingSourceTraffic) {
        // Imported opposing poses retain decreasing source route distance.
        // The ordinary ascending cursor would forecast turns behind them and
        // retire a selected fork while the car was still approaching it.
        driver->nextConnectionIndex=static_cast<int32_t>(carRecoveryConnectionAtDistance(registry,distance));
        if(registry->connections[driver->nextConnectionIndex].routeDistance>distance)advanceCursor();
    }
    for (int slot=0;slot<8;++slot) {
        DriverAIConnectionChoice* choice=&driver->connectionChoices[slot];
        if (choice->active && (size_t)choice->connectionIndex>=registry->connectionCount) {
            choice->active=0;
            if (choice->connectionIndex==driver->selectedConnectionIndex)
                driver->selectedConnectionIndex=-1;
            continue;
        }
        if(choice->active && !ownsConnection(&registry->connections[choice->connectionIndex])) {
            choice->active=0;
            if(choice->connectionIndex==driver->selectedConnectionIndex)driver->selectedConnectionIndex=-1;
            continue;
        }
        bool retainedCurrentNext=false;
        if(choice->active && choice->accepted && sourceOrigins && driver->kind==CAR_DRIVER_AI &&
            registry->route->nativePreparedPaths && registry->route->nativePreparedInputVersion>=59u &&
            driver->currentRoad && driver->currentRoad->group && driver->currentRoad->group->category==0 &&
            driver->currentRoad->group->sourceDenseGround) {
            const auto& link=registry->connections[choice->connectionIndex];const auto* group=driver->currentRoad->group;
            const auto* route=registry->route;const auto kind=link.flags&7u;
            // PC update_path_branch retains its chosen next section while
            // it is still a candidate at the actual current section's exit.
            // A shorter speed/command forecast is not a new junction choice.
            retainedCurrentNext=group->id>=0 && group->id<route->sectionCount && link.groupId<route->sectionCount &&
                link.groupId!=group->id && link.poseIndex==0 && !(link.flags&72u) && (kind==0u || kind==2u) &&
                route->sourceSectionEndpoints[group->id*2+1]==route->sourceSectionEndpoints[link.groupId*2];
        }
        if(choice->active && sourceOrigins && !std::isfinite(originDistances[choice->connectionIndex]) && !retainedCurrentNext){
            choice->active=0;if(choice->connectionIndex==driver->selectedConnectionIndex)driver->selectedConnectionIndex=-1;
            continue;
        }
        if (!sourceOrigins && choice->active && trackRouteDistanceDifference(registry->route,distance,
                registry->connections[choice->connectionIndex].routeDistance)*travelDirection>10) {
            choice->active=0;
            if (choice->connectionIndex==driver->selectedConnectionIndex) driver->selectedConnectionIndex=-1;
        }
    }
    // A valid route can have fewer connections than the eight remembered
    // choices. All of them may be behind the car, or marked non-selectable.
    // Neither case consumes a choice slot. End the search after one authored
    // table revolution instead of spinning World forever. Routes that fill
    // the available choices still follow the original source ordering.
    size_t inspected=0;
    while (driverAIConnectionsFreeSlot(driver)!=-1 && inspected<registry->connectionCount) {
        ++inspected;
        const CarRecoveryConnection* connection=&registry->connections[driver->nextConnectionIndex];
        if(!ownsConnection(connection)) {
            advanceCursor();
            continue;
        }
        if(sourceOrigins){
            if(originDistances[driver->nextConnectionIndex]<horizon){
                int32_t lane=-1;driverAISelectConnection(driver,connection,&lane,driver->currentRoad);
                if(driver->result!=CAR_DRIVER_OK)return;
            }
            advanceCursor();continue;
        }
        const float delta=trackRouteDistanceDifference(registry->route,connection->routeDistance,distance)*travelDirection;
        if (delta<0) {
            advanceCursor();
        } else {
            if (!(delta<horizon)) break;
            int32_t lane=-1;driverAISelectConnection(driver,connection,&lane,driver->currentRoad);
            if (driver->result!=CAR_DRIVER_OK) return;
            advanceCursor();
        }
    }
}
static int32_t evaluateRoadCandidate(DriverAIBase* driver,const DriverAIGoal* goal,
    DriverCommand* command,const DriverAIRoadState* road)
{
    float speed,time;
    CarMovement* collision;
    const float horizon=driver->environment->tuning->laneCollisionHorizon;
    return driverLaneEvaluateRoadGoal(goal,command,road,driver->activePerception,driver,0,horizon,&speed,&collision,&time);
}
int32_t driverAIChooseLane(DriverAIBase* driver,const CarRecoveryGroup* group,const CarRecoveryPose* pose,
    int32_t lockSelection,int32_t* lane,const DriverAIRoadState* diagnosticRoad)
{
    (void)diagnosticRoad; /* The original optional call publishes editor selection only. */
    if(!driver||!lane||!driver->controls||!driver->activePerception||!driver->environment||
       !driver->environment->tuning||!driver->environment->simulation){
        if(driver)driver->result=CAR_DRIVER_INVALID_BINDING;
        return 0;
    }
    const int32_t candidates=driver->environment->tuning->laneCandidateCount;
    if(candidates>4){driver->result=CAR_DRIVER_INVALID_BINDING;return 0;}
    DriverCommand command;
    driverCommandInitialize(&command);
    DriverAIGoal goal;
    driverAIGoalInitialize(&goal);
    DriverAIRoadState road;
    driverAIRoadInitialize(&road,driver->kind);
    *lane=driverAILaneForClass(1,driver->physics.routeVehicleClass);
    const int32_t now=driver->physics.movement->bindings.environment->clock->worldTimer;
    driverAIRoadAssign(&road,group,pose,*lane,lockSelection,now);
    if(!group||!pose)return 0;
    ConnectionPlanningScope planningScope(&road);
    const auto* route=driver->physics.movement->bindings.route;
    // Input31 forecasted connected owners from both direction banks and
    // preferred its retained lane. Input32 restores the native ordered lane
    // collision choice; authored links remain inside the spawn direction.
    const bool authoredTraffic31=route && route->nativePreparedInputVersion==31u && driver->kind==CAR_DRIVER_TRAFFIC &&
        group && (group->nativeAuthoredTrafficProfiles&4);
    const int preferred=authoredTraffic31 && driver->currentRoad && driver->currentRoad->group &&
        (driver->currentRoad->group->nativeAuthoredTrafficProfiles&4) && driver->currentRoad->lane>=0 && driver->currentRoad->lane<20?
        driverLaneSelectorForIndex(driver->currentRoad->lane):1;
    for(int32_t attempt=1;attempt<=candidates;++attempt){
        const int32_t selector=authoredTraffic31 && attempt<=2?(attempt==1?preferred:3-preferred):attempt;
        driverAIGoalSet(&goal,selector,NULL,0);
        const int32_t candidate=driverAILaneForClass(selector,driver->physics.routeVehicleClass);
        driverAIRoadSetLane(&road,candidate,lockSelection,now);
        if(evaluateRoadCandidate(driver,&goal,&command,&road)){
            *lane=driverAILaneForClass(selector,driver->physics.routeVehicleClass);
            return 1;
        }
        if(driver->result!=CAR_DRIVER_OK)return 0;
    }
    return 0;
}
/* This caller creates goals without a target. The original goal setter
 * therefore permits only road goals here. Keep the reachable road branches
 * together while the separate actor-path planner is recovered. */
void driverAIPlanCurrentAction(DriverAIBase* driver)
{
    DriverAIAction* action=driver->action;
    if(!action){driver->result=CAR_DRIVER_INVALID_BINDING;return;}
    driverAIActionBuildPlan(action,driver,&driver->perception);
    if(driver->result!=CAR_DRIVER_OK)return;
    if(!action->pathValid){
        free(driver->action);
        driver->action=NULL;
        if(driver->kind!=CAR_DRIVER_AI){driver->result=CAR_DRIVER_INVALID_BINDING;return;}
        driver->action=aiDriverCreateAction(driver->owner.ai,2);
        if(!driver->action||driver->result!=CAR_DRIVER_OK)return;
        driverAIActionBuildPlan(driver->action,driver,&driver->perception);
        if(driver->result!=CAR_DRIVER_OK)return;
    }
    if(driverAIGoalUsesRoad(driver->currentGoal->kind)){
        const int32_t lane=driverAILaneForClass(driver->currentGoal->kind,driver->physics.routeVehicleClass);
        if(lane!=driver->currentRoad->lane)
            driverAIRoadSetLane(driver->currentRoad,lane,0,
                driver->physics.movement->bindings.environment->clock->worldTimer);
    }
}
const DriverAIPolicy driverAIDefaultPolicy={0,0,&applicationLaunchOptions,0,1};
void driverAIOnCollision(DriverAIBase* driver,const CarMovement* other)
{
    CarMovement* movement=driver->physics.movement;
    const DriverAITuning* tuning=driver->environment->tuning;
    if (movement->mode==6) driver->replanDelayTicks=convertFloatToInt32(tuning->collisionReplanDelay);
    const int32_t mode=other && other->bindings.player ? 1:tuning->defaultMovementMode;
    if (mode!=movement->mode && carMovementSetMode(movement,mode)!=CAR_MOVEMENT_OK) {
        driver->result=CAR_DRIVER_MOVEMENT_FAILURE;return;
    }
    if (mode==1) driver->restoreModeDelayTicks=convertFloatToInt32(tuning->collisionRestoreDelay);
}
static const CarRecoveryGroup* groupById(const CarRecoveryPointRegistry* registry,int32_t id)
{
    if(id<0)return NULL;
    for(size_t index=0;index<registry->groupCount;++index)
        if(registry->groups[index].id==id)return &registry->groups[index];
    return NULL;
}
static bool sourceRoadNearEndpoint(const TrackRoute* route,const CarRecoveryPointRegistry* registry,
    const CarRecoveryGroup* group,const CarRecoveryPose* pose,int side)
{
    if(!group || group->category!=0 || group->id<0 || group->id>=route->sectionCount)return false;
    const auto& section=route->sections[group->id];if(section.nodeCount<2)return false;
    const int at=carRecoveryOwnedPoseIndex(group,pose);
    const auto* adjacent=carRecoverySourceAnchor(registry,group->id,side?section.nodeCount-2:1);
    const int boundary=carRecoveryOwnedPoseIndex(group,adjacent);
    return at>=0 && boundary>=0 && (side?at>=boundary:at<=boundary);
}
static bool sourceRoadCommandOwns(const DriverAIBase* driver,const CarRecoveryGroup* group)
{
    if(!driver->controls)return false;
    const auto* registry=driver->physics.movement->bindings.recoveryPoints;bool owned=false;
    for(size_t g=0;g<registry->groupCount;++g)if(&registry->groups[g]==group){owned=true;break;}
    if(!owned)return false;
    for(int p=0;p<driver->controls->command.count;++p){const auto& road=driver->controls->command.points[p].road;
        if(road.group==group && carRecoveryOwnedPoseIndex(group,road.pose)>=0)return true;}
    return false;
}
static bool sourceRoadRetainLocalChoice(const DriverAIBase* driver,
    const CarRecoveryGroup* alternative,const CarRecoveryPose* alternativePose)
{
    const auto* movement=driver->physics.movement;const auto* route=movement->bindings.route;
    const auto* registry=movement->bindings.recoveryPoints;const auto* current=driver->currentRoad;
    if(route->nativePreparedInputVersion<56u || !route->sourceSectionEndpoints || !current ||
       !current->group || current->group==alternative || !sourceRoadCommandOwns(driver,current->group) ||
       !trackSourceRoadContains(route,registry,current->group,current->recovery.recoveryPose,movement->bindings.state->position))return false;
    // PC containing_section keeps the selected local path before a global
    // nearest search. Only the finite quads of a shared original XYZ junction
    // qualify here; an unrelated overlapping deck still uses physical support.
    for(int a=0;a<2;++a)if(sourceRoadNearEndpoint(route,registry,current->group,current->recovery.recoveryPose,a))
        for(int b=0;b<2;++b)if(sourceRoadNearEndpoint(route,registry,alternative,alternativePose,b) &&
            route->sourceSectionEndpoints[current->group->id*2+a]==route->sourceSectionEndpoints[alternative->id*2+b])return true;
    return false;
}
const CarRecoveryGroup* driverAICurrentGroup(DriverAIBase* driver,int32_t refreshIfMissing)
{
    if(refreshIfMissing && (driverAIRoadEmpty(driver->currentRoad) ||
        carRecoveryOwnedPoseIndex(driver->currentRoad->group,
                                  driver->currentRoad->recovery.recoveryPose)<0))
        driverAIRefreshRoad(driver);
    return driver->currentRoad->group;
}
const CarRecoveryPose* driverAICurrentPose(DriverAIBase* driver,int32_t refreshIfMissing)
{
    if(refreshIfMissing && (driverAIRoadEmpty(driver->currentRoad) ||
        carRecoveryOwnedPoseIndex(driver->currentRoad->group,
                                  driver->currentRoad->recovery.recoveryPose)<0))
        driverAIRefreshRoad(driver);
    return driver->currentRoad->recovery.recoveryPose;
}
void driverAIRefreshRoad(DriverAIBase* driver)
{
    if(driver->kind==CAR_DRIVER_TRAFFIC && trafficDriverSourceNavigation58(driver->owner.traffic)) {
        (void)trafficDriverSourceRefreshRoad(driver->owner.traffic);return;
    }
    DriverAIRoadState* road=driver->currentRoad;
    const auto* route=driver->physics.movement->bindings.route;
    const bool sourceGroundOwner=driver->kind==CAR_DRIVER_AI && route &&
        (route->sourceRoadFlags&2u) && route->nativePreparedPaths && route->nativePreparedInputVersion>=52u;
    // Keep the preferred physical-road owner available to the imported
    // finite-corridor query. PAL and earlier inputs retain their reset.
    if(!sourceGroundOwner)driverAIRoadInitialize(road,driver->kind);
    int32_t first=0,last=49;
    if(driver->kind==CAR_DRIVER_TRAFFIC){
        if(!driver->owner.traffic){driver->result=CAR_DRIVER_INVALID_BINDING;return;}
        trafficDriverGetRouteNumbersToUse(driver->owner.traffic,&first,&last);
    }else if(driver->kind!=CAR_DRIVER_AI){driver->result=CAR_DRIVER_INVALID_BINDING;return;}
    else if(route && (route->sourceRoadFlags&2u))
        last=route->sectionCount-1;
    driverAIFindRoad(driver,first,last);
}
void driverAIFindRoad(DriverAIBase* driver,int32_t firstGroup,int32_t lastGroup)
{
    const CarMovement* movement=driver->physics.movement;
    const CarRecoveryPointRegistry* registry=movement->bindings.recoveryPoints;
    const auto* route=movement->bindings.route;
    if(driver->kind==CAR_DRIVER_AI && route && (route->sourceRoadFlags&2u) &&
       route->nativePreparedPaths && route->nativePreparedInputVersion>=52u) {
        const auto* selectedGroup=driver->currentRoad->group;
        const auto* selectedPose=driver->currentRoad->recovery.recoveryPose;
        if(trackSourceGroundRoad(route,registry,movement->bindings.state->position,
            movement->bindings.environment->contact.terrain,&selectedGroup,&selectedPose) &&
           selectedGroup->id>=firstGroup && selectedGroup->id<=lastGroup) {
            if(sourceRoadRetainLocalChoice(driver,selectedGroup,selectedPose)) {
                CarRecoveryPointRegistry local=*registry;local.groups=driver->currentRoad->group;local.groupCount=1;
                const auto* retained=local.groups;const auto* retainedPose=driver->currentRoad->recovery.recoveryPose;
                if(trackSourceGroundRoad(route,&local,movement->bindings.state->position,
                    movement->bindings.environment->contact.terrain,&retained,&retainedPose)) {
                    selectedGroup=retained;selectedPose=retainedPose;
                }
            }
            if(selectedGroup==driver->currentRoad->group &&
               carRecoveryOwnedPoseIndex(selectedGroup,driver->currentRoad->recovery.recoveryPose)>=0) {
                // Refresh a containing road without rerolling its selected
                // lane or restarting the native lane-selection cooldown.
                driver->currentRoad->recovery.recoveryPose=selectedPose;
                return;
            }
            // A lost-road rebind must not reuse a command or connection
            // chosen on the other deck/branch. The native action itself,
            // its timers and random policy remain owned by the controller.
            if(!driver->controls){driver->result=CAR_DRIVER_INVALID_BINDING;return;}
            driverCommandInitialize(&driver->controls->command);
            if(driver->action) {
                driverCommandInitialize(&driver->action->command);
                driver->action->pathValid=0;
            }
            driverAIConnectionsClear(driver);driver->selectedConnectionIndex=-1;
            driver->nextConnectionIndex=static_cast<int32_t>(carRecoveryConnectionAtDistance(registry,selectedPose->routeDistance));
            driverAIRoadInitialize(driver->currentRoad,driver->kind);
            driverAISetRoad(driver,selectedGroup,selectedPose);
            return;
        }
        // Outside every finite source road, use the existing lost-road
        // search rather than inventing a corridor or future connection.
        driverAIRoadInitialize(driver->currentRoad,driver->kind);
    }
    const CarRecoveryGroup* previous=driver->currentRoad->group;
    const bool imported=(registry->route->sourceRoadFlags&1u)!=0;
    const uint32_t searchFlags=3u | (imported?CAR_RECOVERY_USE_ELEVATION:0u);
    const CarRecoveryGroup* selectedGroup=NULL;
    const CarRecoveryPose* selectedPose=NULL;
    float closest=999999.0f;
    for(int32_t pass=0;pass<2&&!selectedGroup;++pass){
        for(int32_t id=firstGroup;id<=lastGroup;++id){
            const CarRecoveryGroup* group=groupById(registry,id);
            if(!group)continue;
            if(registry->route->nativePreparedInputVersion>=31u && driver->kind==CAR_DRIVER_TRAFFIC &&
                (group->nativeAuthoredTrafficProfiles&4) && (group->nativeAuthoredTrafficProfiles&2))continue;
            if(imported && driver->kind==CAR_DRIVER_AI && group->category!=0)continue;
            if(!imported && pass==0&&!carRecoveryGroupContainsRouteDistance(group,movement->routeLocation.distance))continue;
            const CarRecoveryPose* pose=carRecoveryFindInGroup(registry,group,movement->bindings.state->position,999999.0f,0.0f,searchFlags);
            if(!pose)continue;
            float point[4];driverRoadPointPosition(pose,point,0.0f,0.0f);
            const float x=movement->bindings.state->position[0]-point[0];
            const float y=movement->bindings.state->position[1]-point[1];
            const float z=movement->bindings.state->position[2]-point[2];
            const float xx=x*x;
            const float yy=y*y;
            const float zz=z*z;
            const float distance=sqrtf((xx+yy)+zz);
            if(distance<closest && (imported || group!=previous)){
                selectedGroup=group;selectedPose=pose;closest=distance;
            }
        }
    }
    if(selectedGroup&&selectedPose)driverAISetRoad(driver,selectedGroup,selectedPose);
    else driverAIRoadInitialize(driver->currentRoad,driver->kind);
}
void driverAISetRoad(DriverAIBase* driver,const CarRecoveryGroup* group,const CarRecoveryPose* pose)
{
    if(!group||!pose)return;
    if(carRecoveryOwnedPoseIndex(group,pose)<0) {
        driver->result=CAR_DRIVER_MISSING_ROAD;
        return;
    }
    driver->previousGroupId=driver->currentRoad->group?driver->currentRoad->group->id:-1;
    int32_t lane=0;
    driverAIChooseLane(driver,group,pose,1,&lane,NULL);
    if(driver->result!=CAR_DRIVER_OK)return;
    const int32_t now=driver->physics.movement->bindings.environment->clock->worldTimer;
    driverAIRoadAssign(driver->currentRoad,group,pose,lane,1,now);
}
void driverAIUpdateRoad(DriverAIBase* driver)
{
    if(driver->kind==CAR_DRIVER_TRAFFIC && trafficDriverSourceNavigation58(driver->owner.traffic)) {
        (void)trafficDriverSourceRefreshRoad(driver->owner.traffic);return;
    }
    DriverAIRoadState* road=driver->currentRoad;
    if(driverAIRoadEmpty(road)){
        driverAIRefreshRoad(driver);
        return;
    }
    const CarRecoveryGroup* group=road->group;
    const CarRecoveryPose* previous=road->recovery.recoveryPose;
    const int32_t previousIndex=carRecoveryOwnedPoseIndex(group,previous);
    if(previousIndex<0) {
        // A stale route after a track/Replay owner change must be reacquired
        // through the existing AI road refresh, not dereferenced as geometry.
        driverAIRefreshRoad(driver);
        return;
    }
    const float* position=driver->physics.movement->bindings.state->position;
    const float x=position[0]-previous->position[0];
    const float y=position[1]-previous->position[1];
    const float first=x*previous->direction[1];
    const float second=y*previous->direction[0];
    const float lateral=first-second;
    const float halfExtent=driver->perception.lateralExtent;
    const bool outside=previous->halfWidths[1]<lateral-halfExtent||lateral+halfExtent < -previous->halfWidths[0];
    // A sparse following source sample can turn far away from the current
    // incoming segment. Its infinite tangent must not discard a containing
    // authored road quad and reset the actual selected lane/route owner.
    if(outside && !trackSourceRoadContains(driver->physics.movement->bindings.route,
        driver->physics.movement->bindings.recoveryPoints,group,previous,position)){
        driverAIRefreshRoad(driver);
        return;
    }
    const CarRecoveryPose* following=carRecoveryFirstFollowingPose(group,position,previous);
    const int32_t atEnd=following==NULL;
    if(atEnd)following=&group->poses[group->poseCount-1];
    road->recovery.recoveryPose=following;
    int32_t changed=0;
    const int32_t followingIndex=carRecoveryOwnedPoseIndex(group,following);
    if(followingIndex<0) {
        driverAIRefreshRoad(driver);
        return;
    }
    for(int32_t index=previousIndex;index<=followingIndex;++index){
        const CarRecoveryPose* pose=&group->poses[index];
        if((pose->flags&255u)==255u)continue;
        const CarRecoveryConnection* connection=carRecoveryPointConnection(
            driver->physics.movement->bindings.recoveryPoints,pose);
        if(!connection){driver->result=CAR_DRIVER_MISSING_ROAD;return;}
        int32_t lane=-1;
        if(driverAISelectConnection(driver,connection,&lane,road)){
            connection=driverAIResolveImportedConnection(driver,group,connection,&lane);
            driver->previousGroupId=driverAIRoadEmpty(road)?-1:road->group->id;
            const CarRecoveryPointRegistry* registry=driver->physics.movement->bindings.recoveryPoints;
            const CarRecoveryGroup* nextGroup=carRecoveryConnectionGroup(registry,connection);
            const CarRecoveryPose* nextPose=carRecoveryConnectionPose(registry,connection);
            if (carRecoveryOwnedPoseIndex(nextGroup,nextPose)<0) {
                driver->result=CAR_DRIVER_MISSING_ROAD;
                return;
            }
            const int32_t now=driver->physics.movement->bindings.environment->clock->worldTimer;
            driverAIRoadAssign(road,nextGroup,nextPose,lane,1,now);
            changed=1;
            if(connection->properties==1u)
                driver->connectionDelayTicks=convertFloatToInt32(driver->environment->tuning->connectionDelay);
            break;
        }
        if(driver->result!=CAR_DRIVER_OK)return;
    }
    if(atEnd&&!changed)driverAIRefreshRoad(driver);
}
#include "indep/inc/Timer.hpp"
static int32_t setMode(DriverAIBase* driver,int32_t mode)
{
    if(carMovementSetMode(driver->physics.movement,mode)==CAR_MOVEMENT_OK)return 1;
    driver->result=CAR_DRIVER_MOVEMENT_FAILURE;
    return 0;
}

void driverAIUpdateMovementMode(DriverAIBase* driver)
{
    CarMovement* movement=driver->physics.movement;
    const auto* policy=driver->environment->policy;
    // PAL1919B0: NeedBelt=false also exits an already active belt mover.
    bool useBelt=policy->beltMovementEnabled && driverAICanUseBelt(driver);
    const auto* route=movement->bindings.route;
    const bool sourceObstacles=(driver->sourcePolicy && !route->nativePreparedPaths) ||
        (driver->kind==CAR_DRIVER_AI && (route->sourceRoadFlags&2u) &&
         route->nativePreparedPaths && route->nativePreparedInputVersion>=58u) ||
        (driver->kind==CAR_DRIVER_TRAFFIC && trafficDriverSourceNavigation58(driver->owner.traffic));
    if(useBelt && sourceObstacles &&
       aiControlsSourceRequiresPhysics(driver->controls))useBelt=false;
    if(useBelt){
        if(movement->mode!=6&&!setMode(driver,6))return;
        beltMoverActivate(movement->belt);
    }else if(movement->mode==6)
        (void)setMode(driver,driver->environment->tuning->defaultMovementMode);
}
static void setWaitingInterval(DriverAIBase* driver,float randomRange,float base)
{
    const float interval=vectorDefaultRandomFloat(randomRange)+base;
    const float ticks=interval*4000.0f;
    driver->waitIntervalTicks=convertFloatToInt32(ticks+0.5f);
    const int32_t now=driver->physics.movement->bindings.environment->clock->worldTimer;
    const float seconds=(float)now*0.0002500000118743628f;
    const float roundedTicks=seconds*4000.0f;
    driver->waitStartTicks=convertFloatToInt32(roundedTicks+0.5f);
}
static DriverAIAction* createCruise(DriverAIBase* driver)
{
    DriverAIAction* action=(DriverAIAction*)malloc(sizeof(*action));
    if(!action){driver->result=CAR_DRIVER_ALLOCATION_FAILURE;return NULL;}
    return driverAIActionInitializeCruise(action,0,-1.0f,
        driver->physics.movement->bindings.environment->clock->worldTimer);
}
int32_t driverAICanUseBelt(const DriverAIBase* driver)
{
    const CarMovement* movement=driver->physics.movement;
    if(driver->controls->command.count<3||*movement->bindings.applicationState==8||
        timerRunning(driver->replanDelayTicks)||timerRunning(driver->restoreModeDelayTicks)||
        movement->bindings.state->forwardSpeed<5.0f||movement->bindings.state->activeContactCount<=0||
        !driver->action)return 0;
    const auto* route=movement->bindings.route;
    if(driver->kind==CAR_DRIVER_AI && route && (route->sourceRoadFlags&2u) &&
       route->nativePreparedPaths && route->nativePreparedInputVersion>=57u &&
       std::equal(driver->controls->command.points[0].position,
           driver->controls->command.points[0].position+3,driver->controls->command.points[1].position)) {
        // Distinct decision records can share one source junction point.
        // A zero first span gives the Belt curve no incoming endpoint
        // tangent; it cannot project a car still approaching that junction.
        // Keep the command's semantic anchors and use the native physical
        // mover until an ordinary replan publishes a valid incoming span.
        return 0;
    }
    const int32_t kind=driver->action->kind;
    if(kind==6||kind==7||kind==10||kind==8||kind==9||
        movement->bindings.owner->driverInfo->behaviorProfile==-2)return 0;
    const WorldSimulation* simulation=driver->environment->simulation;
    if(worldGetDistanceToClosestPlayer3D(simulation->world,movement->bindings.state->position)<120.0f)return 0;
    return !((float)simulation->race->elapsedTicks*0.0002500000118743628f<30.0f);
}
static void sampleProgress(DriverAIBase* driver,float elapsed)
{
    if(!driver->action||driver->action->kind==6||!timerRunning(driver->progressSampleTicks)||
        gameTimerAdvance(&driver->progressSampleTicks,elapsed))return;
    CarMovement* movement=driver->physics.movement;
    const RaceCarEntry* entry=movement->bindings.owner->raceEntry;
    if(!entry||!movement->bindings.route){driver->result=CAR_DRIVER_MISSING_ROAD;return;}
    driver->progressSampleTicks=6000;
    const float rate=fabsf(entry->progressRate);
    driverHistoryPush(&driver->progressHistory,movement->bindings.route->length*rate);
    const WorldSimulation* simulation=driver->environment->simulation;
    const int32_t nearPlayer=worldGetDistanceToClosestPlayer3D(simulation->world,
        movement->bindings.state->position)<50.0f;
    const int32_t now=movement->bindings.environment->clock->worldTimer;
    if(!carMotionWindowActive(movement->bindings.ownerMotion,now)&&
        driver->progressHistory.count==driver->progressHistory.capacity&&
        driver->progressHistory.value<0.20000000298023224f&&!nearPlayer)
        carMotionRequestRecovery(movement->bindings.ownerMotion,&movement->bindings.environment->recovery);
}
static int32_t selectedThisFrame(const DriverAIBase* driver)
{
    const WorldSimulation* simulation=driver->environment->simulation;
    const World* world=simulation->world;
    const Car* car=driver->physics.movement->bindings.owner;
    // Scheduling uses simulation iterations. The elapsed-time frame
    // accumulator can advance by more than one and skip eligible Cars.
    const int32_t frame=simulation->clock->worldLoopCounter;
    const int32_t group=car->driverInfo->driverClass;
    if(group==2 || group==3){
        const int32_t first=group==2 ? world->firstGroupEnd:world->thirdGroupEnd;
        const int32_t last=group==2 ? world->secondGroupEnd:world->totalCars;
        const int32_t tableIndex=static_cast<std::int32_t>(car->tableIndex);
        return tableIndex>=first && tableIndex<last &&
            world->carTable[tableIndex]==car &&
            hp2::ai::GroupCarDue(frame,tableIndex-first,last-first,group==2 ? 8:6);
    }
    return driver->thinkDelay<=driver->activePerception->lateralExtent;
}
static void updateTargetPath(DriverAIBase* driver)
{
    DriverAIGoal* goal=driver->currentGoal;
    if(!driverAIGoalUsesTarget(goal->kind)||!goal->target->bindings.player)return;
    driver->result=driverPerceptionUpdate(driver->activePerception,&driver->physics,
        driver->environment,driver->currentRoad!=NULL);
    if(driver->result!=CAR_DRIVER_OK)return;
    if(!driverPerceptionFind(driver->activePerception,goal->target))return;
    DriverCommand command;
    driverCommandInitialize(&command);
    driverLanePlanGoal(goal,&command,driver->currentRoad,driver->activePerception,driver,0);
    if(driver->result==CAR_DRIVER_OK)aiControlsSetCommand(driver->controls,&command);
}
void driverAIThink(DriverAIBase* driver,float elapsed)
{
    CarMovement* movement=driver->physics.movement;
    const DriverAIEnvironment* environment=driver->environment;
    WorldSimulation* simulation=environment->simulation;
    const DriverAIPolicy* policy=environment->policy;
    const DriverAITuning* tuning=environment->tuning;
    if(!policy||!tuning||!environment->specialPursuit||!simulation||!simulation->race||
        !simulation->clock||!simulation->world||!simulation->collisions||!movement->bindings.applicationState){
        driver->result=CAR_DRIVER_INVALID_BINDING;return;
    }
    const int32_t now=movement->bindings.environment->clock->worldTimer;
    if(!raceFrameIsDriving(simulation->race,*environment->specialPursuit)){
        float targetSpeed=0.0f;
        if(simulation->race->state>=2){
            if(!timerRunning(driver->waitIntervalTicks)){
                driver->waitMoving=vectorDefaultRandomBounded(2)!=0;
                if(driver->waitMoving)setWaitingInterval(driver,0.25f,0.3499999940395355f);
                else setWaitingInterval(driver,1.0f,1.5f);
            }else{
                const float interval=(float)driver->waitIntervalTicks*0.0002500000118743628f;
                const int32_t ticks=(int32_t)((uint32_t)now-(uint32_t)driver->waitStartTicks);
                const float seconds=(float)ticks*0.0002500000118743628f;
                if(interval<seconds){
                    driver->waitMoving^=1;
                    if(driver->waitMoving)setWaitingInterval(driver,0.25f,0.3499999940395355f);
                    else setWaitingInterval(driver,1.0f,1.5f);
                }
            }
            if(driver->waitMoving)targetSpeed=100.0f;
        }
        aiControlsSetTarget(driver->controls,1,targetSpeed,0.0f,0.0f);
        driverAIPointAlongHeading(driver);
        return;
    }
    sampleProgress(driver,elapsed);
    if(driver->result!=CAR_DRIVER_OK)return;
    if(timerRunning(driver->restoreModeDelayTicks)&&
        !gameTimerAdvance(&driver->restoreModeDelayTicks,elapsed)){
        if(movement->bindings.state->activeContactCount<4)driver->restoreModeDelayTicks=4000;
        else if(!setMode(driver,tuning->defaultMovementMode))return;
    }
    if(timerRunning(driver->replanDelayTicks)){
        if(movement->mode==6&&!setMode(driver,tuning->defaultMovementMode))return;
        gameTimerAdvance(&driver->replanDelayTicks,elapsed);
    }
    gameTimerAdvance(&driver->linkedPlayerRemainingTicks,elapsed);
    gameTimerAdvance(&driver->linkedPlayerCooldownTicks,elapsed);
    gameTimerAdvance(&driver->connectionDelayTicks,elapsed);
    DriverAIPerception* perception=driver->activePerception;
    driver->thinkDelay=driver->thinkDelay-elapsed;
    perception->count=0;perception->lateralExtent=0.0f;perception->forwardExtent=0.0f;
    if(!selectedThisFrame(driver)&&driver->action){updateTargetPath(driver);return;}
    driver->thinkDelay=driver->thinkDelay+0.10000000149011612f;
    driverAIConnectionsUpdate(driver);
    if(driver->result!=CAR_DRIVER_OK)return;
    driver->result=driverPerceptionUpdate(perception,&driver->physics,environment,driver->currentRoad!=NULL);
    if(driver->result!=CAR_DRIVER_OK)return;
    driverAIUpdateRoad(driver);
    if(driver->result!=CAR_DRIVER_OK)return;
    if(driverAIRoadEmpty(driver->currentRoad)){
        driverAIPointAlongHeading(driver);
        aiControlsSetTarget(driver->controls,1,0.0f,0.0f,0.0f);
        return;
    }
    if(simulation->collisions->carPolicy.collisionDisabled){
        if(!driver->action)driver->action=createCruise(driver);
        else if(driver->action->kind!=5){
            free(driver->action);driver->action=NULL;
            if(driver->kind==CAR_DRIVER_AI)driver->action=aiDriverCreateAction(driver->owner.ai,5);
        }else driverAIActionBuildPlan(driver->action,driver,&driver->perception);
    }else{
        if(!driver->action)driver->action=createCruise(driver);
        else{
            driverAIActionUpdateStatus(driver->action,driver,&driver->perception);
            if(driver->result!=CAR_DRIVER_OK)return;
            if(driverAIActionFinished(driver->action)){
                free(driver->action);driver->action=NULL;
                if(driver->kind==CAR_DRIVER_AI)driver->action=aiDriverCreateAction(driver->owner.ai,11);
            }else{
                DriverAIAction* selected=driverAISelectAction(driver);
                if(selected){free(driver->action);driver->action=selected;}
            }
        }
        if(driver->action&&driver->result==CAR_DRIVER_OK)driverAIPlanCurrentAction(driver);
    }
    if(driver->result!=CAR_DRIVER_OK)return;
    if(!driver->action){driver->result=CAR_DRIVER_INVALID_BINDING;return;}
    driverAIApplyAction(driver);
    if(driver->result!=CAR_DRIVER_OK)return;
    driverAIUpdateMovementMode(driver);
    if(driver->result!=CAR_DRIVER_OK)return;
    perception->forwardExtent=0.0f;perception->count=0;perception->lateralExtent=0.0f;
}
static CarMovement* movementForCar(const WorldSimulation* simulation,const Car* car)
{
    const size_t index=car->tableIndex;
    if(index>=simulation->frameCount||index>=WORLD_MAX_CARS||
       simulation->world->carTable[index]!=car||!simulation->frames[index])return NULL;
    return carFrameMovement(simulation->frames[index]);
}
CarDriverResult driverPerceptionUpdate(DriverAIPerception* perception,
    const DriverPhysicsVehicle* vehicle,const DriverAIEnvironment* environment,int32_t enabled)
{
    if(!perception)return CAR_DRIVER_INVALID_BINDING;
    if(!perception->movement||!enabled)return CAR_DRIVER_OK;
    if(!vehicle||!vehicle->movement||perception->movement!=vehicle->movement)
        return CAR_DRIVER_INVALID_BINDING;
    if(!environment||!environment->simulation||!environment->simulation->world||
       !environment->simulation->frames)return CAR_DRIVER_INVALID_BINDING;
    const WorldSimulation* simulation=environment->simulation;
    CarMovement* movement=vehicle->movement;
    VehicleState* state=movement->bindings.state;
    memset(perception->neighbors,0,sizeof(perception->neighbors));
    float range=driverPlanningDistance(vehicle);
    const float acceleration=driverAvailableAcceleration(vehicle,state->speed);
    if(movement->bindings.ownerMotion->inputCategory==CAR_DRIVER_TRAFFIC)
        range*=vehicle->tuning->trafficDistanceScale;
    int32_t count=0;
    const Car* root=&simulation->world->carList;
    for(const Car* car=root->next;car!=root;car=car->next){
        if(count>=DRIVER_AI_NEIGHBORS)continue;
        CarMovement* other=movementForCar(simulation,car);
        if(!other)return CAR_DRIVER_INVALID_BINDING;
        const CarMotionState* motion=other->bindings.ownerMotion;
        if(((motion->transitionFlag^1)&(int32_t)motion->actionEnabled)==0)continue;
        DriverAINeighbor* neighbor=&perception->neighbors[count];
        const VehicleState* otherState=other->bindings.state;
        driverPerceptionLocalPoint(state,neighbor->localPosition,otherState->position);
        for(int lane=0;lane<2;++lane)
            neighbor->travelRelativeVelocity[lane]=otherState->velocity[lane]-state->velocity[lane];
        neighbor->movement=other;
        const float xSquared=neighbor->localPosition[0]*neighbor->localPosition[0];
        const float ySquared=neighbor->localPosition[1]*neighbor->localPosition[1];
        const float distance=sqrtf(xSquared+ySquared);
        const float routeDistance=fabsf(trackRouteDistanceDifference(movement->bindings.route,
            other->routeLocation.distance,movement->routeLocation.distance));
        if(range<distance&&!driverPerceptionNeighborCanReach(neighbor,vehicle,acceleration))continue;
        if(range*3.0f<routeDistance)continue;
        ++count;
        const uint16_t heading=vectorAtan2Angle(state->velocity[0],state->velocity[1]);
        float yaw[16],velocity[4]={neighbor->travelRelativeVelocity[0],
            neighbor->travelRelativeVelocity[1],otherState->velocity[2]-state->velocity[2],0.0f};
        rotationMatrixIdentity(yaw);
        motionMatrixRotateYaw(yaw,yaw,(uint16_t)(0x4000u-heading));
        vectorMatrixTransformPoint(velocity,yaw,velocity);
        neighbor->travelRelativeVelocity[0]=velocity[0];
        neighbor->travelRelativeVelocity[1]=velocity[1];
        float minimum[4],maximum[4];
        DriverPhysicsVehicle otherVehicle=*vehicle;otherVehicle.movement=other;
        driverCollisionBounds(&otherVehicle,minimum,maximum);
        const float halfX=(maximum[0]-minimum[0])*0.5f;
        const float halfY=(maximum[1]-minimum[1])*0.5f;
        const float cosine=vectorCosineAngle((uint16_t)(otherState->heading-state->heading));
        const float weight=cosine*cosine;
        const float complement=1.0f-weight;
        neighbor->effectiveHalfExtents[0]=weight*halfY+complement*halfX;
        neighbor->effectiveHalfExtents[1]=weight*halfX+complement*halfY;
    }
    perception->count=count;
    DriverAINeighbor sorted[DRIVER_AI_NEIGHBORS];
    memcpy(sorted,perception->neighbors,sizeof(sorted));
    DriverAINeighbor* order[DRIVER_AI_NEIGHBORS];
    for(int32_t index=0;index<count;++index)order[index]=&sorted[index];
    for(int32_t pass=0;pass<count;++pass){
        for(int32_t index=0;index<count-1;++index){
            if(order[index]->localPosition[1]<order[index+1]->localPosition[1]){
                DriverAINeighbor* swap=order[index];order[index]=order[index+1];order[index+1]=swap;
            }
        }
    }
    for(int32_t index=0;index<count;++index)perception->neighbors[index]=*order[index];
    float minimum[4],maximum[4];
    driverCollisionBounds(vehicle,minimum,maximum);
    perception->lateralExtent=maximum[1];
    perception->forwardExtent=maximum[0];
    return CAR_DRIVER_OK;
}


void driverAIReactToTarget(DriverAIBase* driver,CarMovement* target,
    const DriverAIPerception* perception)
{
    const int32_t bodyCategory=target->bindings.info->bodyCategory;
    if(bodyCategory==1||bodyCategory==2)return;
    CarMovement* own=driver->physics.movement;
    if(!own->bindings.applicationState){driver->result=CAR_DRIVER_INVALID_BINDING;return;}
    if(*own->bindings.applicationState!=8&&target->bindings.ownerMotion->inputCategory!=1)return;
    const DriverAINeighbor* neighbor=driverPerceptionFind(driver->activePerception,target);
    if(!neighbor){driver->result=CAR_DRIVER_INVALID_BINDING;return;}
    const int32_t category=own->bindings.ownerMotion->inputCategory;
    if(category==2){
        if(!driverCollisionNeighborEligible(neighbor,perception))return;
    }else if(category!=3)return;
    WorldSimulation* simulation=driver->environment->simulation;
    const uint32_t index=own->bindings.owner->tableIndex;
    if(index>=simulation->frameCount||!simulation->frames||!simulation->frames[index]||
        carFrameMovement(simulation->frames[index])!=own){
        driver->result=CAR_DRIVER_INVALID_BINDING;return;
    }
    World* world=simulation->world;
    // PAL1930B4..1930F4: retain each scalar rounding boundary after the
    // actual World RNG calls, including the separate final-release offset.
    const float first=bScalarAdd(worldRandomFloat(world,0.4000000059604645f),0.30000001192092896f);
    const float interval=bScalarAdd(first,-0.20000000298023224f);
    const float second=bScalarAdd(worldRandomFloat(world,0.20000000298023224f),0.15000000596046448f);
    const float offset=bScalarAdd(second,-0.10000000149011612f);
    const float third=bScalarAdd(worldRandomFloat(world,0.4000000059604645f),0.30000001192092896f);
    float duration=bScalarAdd(third,-0.20000000298023224f);
    int32_t phase=worldRandomFloat(world,1.0f)<0.5f;
    float controlChance=1.0f;
    if(50.0f<neighbor->travelRelativeVelocity[1]){
        phase=1;
        duration=bScalarAdd(duration,0.6000000238418579f);
    }else if(!(own->bindings.owner->driverInfo->driverClass==3&&neighbor->travelRelativeVelocity[1]<-3.0f)){
        if(target->bindings.player)controlChance=0.75f;
        else controlChance=perception->count<6?0.07500000298023224f:0.05000000074505806f;
    }
    const int32_t control=worldRandomFloat(world,1.0f)<controlChance;
    int32_t visual=0;
    if(control){
        const float visualChance=50.0f<neighbor->travelRelativeVelocity[1]?0.8999999761581421f:0.5f;
        visual=worldRandomFloat(world,1.0f)<visualChance;
    }
    carFrameBeginBlink(simulation->frames[index],visual,control,phase,interval,offset,duration);
}


/* PAL-only controller stop-delay helper, PAL1908D8..1908F0.
 * Original callers pass their actual AICarController; no Beta method name
 * is inferred for this release addition. */

void driverAISetStopDelay(DriverAIBase* driver,float seconds)
{
    driver->stopDelaySeconds=minimumFinite(driver->stopDelaySeconds,seconds);
    driver->actionCode=6;
}
