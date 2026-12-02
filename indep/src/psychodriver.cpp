#include "indep/inc/PsychoDriver.hpp"
#include "CarSounds.hpp"
#include "indep/inc/Collision.hpp"
#include "indep/inc/AICarController.hpp"
#include "indep/inc/CarInfo.hpp"
#include "indep/inc/World.hpp"
#include "indep/inc/CarDriver.hpp"
#include "bware/inc/bMath.hpp"
#include "indep/inc/Table.hpp"
#include "indep/inc/DrivingChoice.hpp"
#include "indep/inc/TrafficDriver.hpp"
#include "bware/inc/bMath.hpp"

#include <string.h>

void aiControlsSetCommand(AIControls* controls,const DriverCommand* command)
{
    if (!command || command->count<0 || command->count>DRIVER_COMMAND_CAPACITY) return;
    driverCommandCopy(&controls->command,command);
    const auto* movement=controls->bindings.movement;
    const auto* driver=movement && movement->bindings.owner ?
        static_cast<const CarDriver*>(movement->bindings.owner->controller):nullptr;
    const bool sourceTraffic=movement && movement->bindings.route &&
        (movement->bindings.route->sourceRoadFlags&2u) && driver && driver->kind==CAR_DRIVER_TRAFFIC &&
        (!movement->bindings.route->nativePreparedPaths || trafficDriverSourceNavigation58(driver->owner.traffic));
    const bool sourceRacer=movement && movement->bindings.route &&
        (movement->bindings.route->sourceRoadFlags&2u) &&
        (!movement->bindings.route->nativePreparedPaths || movement->bindings.route->nativePreparedInputVersion>=52u) &&
        driver && driver->kind==CAR_DRIVER_AI;
    if(!sourceTraffic && !sourceRacer)driverCommandResample(&controls->command);
    else {
        // Equal-distance replacement moves interior source bends and leaves
        // their road/speed references attached to different coordinates.
        // Imported traffic already provides its physical piecewise-linear
        // command; distance lookups consume that exact irregular spacing.
        // PC racer commands likewise own their source bends and the
        // explicit passing point at lastSpeedPoint. Moving either leaves
        // their road/speed indices attached to different world coordinates.
        hp2::Require(controls->command.count==command->count,
            "Imported actuator changed its source command count");
        for(int32_t i=0;i<command->count;++i)
            hp2::Require(memcmp(controls->command.points[i].position,command->points[i].position,sizeof(command->points[i].position))==0 &&
                controls->command.points[i].targetSpeed==command->points[i].targetSpeed &&
                controls->command.points[i].road.group==command->points[i].road.group &&
                controls->command.points[i].road.pose==command->points[i].road.pose &&
                controls->command.points[i].laneIndex==command->points[i].laneIndex,
                "Imported actuator moved a source bend or its speed/road owner");
    }
}

void aiControlsSetTargetPoint(AIControls* controls,const float point[2]) {controls->targetPoint[0]=point[0];controls->targetPoint[1]=point[1];}
const float* aiControlsTargetPoint(const AIControls* controls) {return controls->targetPoint;}
void aiControlsSetLookAheadScale(AIControls* controls,float scale) {controls->lookAheadScale=scale;}
float aiControlsTargetSpeed(const AIControls* controls) {return controls->targetSpeed;}
float aiControlsTargetDuration(const AIControls* controls) {return controls->targetDuration;}
void aiControlsFullThrottle(AIControls* controls) {CarControls* output=controls->bindings.movement->bindings.controls;output->throttle=1;output->brake=0;output->handbrake=0;}
void aiControlsNeutralGear(AIControls* controls) {controls->bindings.movement->bindings.controls->gearRequest=-1;}

#include "indep/inc/Replay.hpp"
// Full final PAL139980..139A64. In particular, the final speed tolerance,
// handbrake timer and reverse hysteresis differ from the earlier beta body.
void aiControlsSnapshot(AIControls* controls,ReplaySnapshot* snapshot)
{
    replaySnapshotBeginSection(snapshot,nullptr,"PsychoDriver");
    replaySnapshotMoveFloat(snapshot,&controls->lookAheadScale);
    replaySnapshotMoveFloat(snapshot,&controls->targetSpeed);
    replaySnapshotMoveFloat(snapshot,&controls->targetDuration);
    replaySnapshotMoveFloat(snapshot,&controls->speedTolerance);
    replaySnapshotMoveData(snapshot,controls->targetPoint,8,-1,0);
    replaySnapshotMoveData(snapshot,&controls->enabled,1,4,0);
    replaySnapshotMoveFloat(snapshot,&controls->forcedHandbrakeTime);
    replaySnapshotMoveData(snapshot,&controls->reverseHysteresis,1,4,0);
    driverFilterSnapshot(&controls->headingError,snapshot);
    driverFilterSnapshot(&controls->velocityHeadingError,snapshot);
    driverFilterSnapshot(&controls->speedError,snapshot);
    carDriverInputSnapshot(controls->bindings.movement,&controls->command,snapshot);
    replaySnapshotEndSection(snapshot);
}


static const float proportionalSamples[10]={.275f,.204f,.148f,.115f,.09f,.074f,.057f,.049f,.043f,.04f};
static const float derivativeSamples[10]={.156f,.123f,.107f,.09f,.082f,.076f,.071f,.067f,.064f,.062f};
static const float integralSamples[10]={.21f,.244f,.267f,.29f,.305f,.321f,.328f,.336f,.341f,.344f};
static const float lookAheadSamples[10]={15,18,23.3f,28,34.8f,40.3f,45.8f,49.4f,53.1f,55.9f};
static const float steeringLimitSamples[10]={45,30,20,12,8,6,4.5f,4.2f,4.1f,4};
static const float steeringRateSamples[10]={4,2,1,.5f,.27f,.14f,.1f,.1f,.1f,.1f};
static const SampledCurve proportionalCurve={proportionalSamples,10,0,160,.05625f};
static const SampledCurve derivativeCurve={derivativeSamples,10,0,160,.05625f};
static const SampledCurve integralCurve={integralSamples,10,0,160,.05625f};
static const SampledCurve lookAheadCurve={lookAheadSamples,10,0,160,.05625f};
static const SampledCurve steeringLimitCurve={steeringLimitSamples,10,0,160,.05625f};
static const SampledCurve steeringRateCurve={steeringRateSamples,10,0,160,.05625f};
static const float handlingProportional[6]={.9f,1,.8f,1,.5f,0};
static const float handlingIntegral[6]={.2f,0,.1f,0,0,0};
static const float handlingDerivative[6]={.3f,.08f,.18f,0,.5f,0};
static const float handlingLookAhead[6]={.55f,.4f,.35f,.3f,1,0};

static float clamp(float value,float low,float high)
{
    return minimumFinite(maximumFinite(value,low),high);
}

CarDriverResult aiControlsInitialize(AIControls* controls,const AIControlsBindings* bindings)
{
    if (!controls || !bindings || !bindings->movement || !bindings->vehicle || !bindings->clock ||
        !bindings->movement->bindings.state || !bindings->movement->bindings.controls)
        return CAR_DRIVER_INVALID_BINDING;
    memset(controls,0,sizeof(*controls));controls->bindings=*bindings;
    driverCommandInitialize(&controls->command);
    CarControls* output=bindings->movement->bindings.controls;
    output->steeringAngle=0;output->throttle=0;output->brake=0;output->handbrake=0;
    output->gearRequest=1;output->nitroRequest=0;
    controls->lookAheadScale=1;controls->enabled=1;controls->reverseHysteresis=1;
    if (!driverFilterInitialize(&controls->headingError,15,5) ||
        !driverFilterInitialize(&controls->velocityHeadingError,15,5) ||
        !driverFilterInitialize(&controls->speedError,6,3)) {
        aiControlsDispose(controls);controls->result=CAR_DRIVER_ALLOCATION_FAILURE;
        return controls->result;
    }
    aiControlsClearAngleFilters(controls);aiControlsClearSpeedFilter(controls);
    return controls->result=CAR_DRIVER_OK;
}

void aiControlsDispose(AIControls* controls)
{
    driverFilterDispose(&controls->headingError);driverFilterDispose(&controls->velocityHeadingError);
    driverFilterDispose(&controls->speedError);aiControlsStopHorn(controls);
}

float aiControlsWrappedAngleRadians(uint16_t angle)
{
    float radians=(float)angle*0.000095873801910784f;
    if (radians>3.141590118408203f) radians-=6.283180236816406f;
    else if (radians < -3.141590118408203f) radians+=6.283180236816406f;
    return radians;
}

uint16_t aiControlsMeasureAngles(const AIControls* controls,float* headingError,float* velocityError)
{
    const VehicleState* state=controls->bindings.movement->bindings.state;
    const uint16_t target=vectorAtan2Angle(controls->targetPoint[0]-state->position[0],
                                         controls->targetPoint[1]-state->position[1]);
    *headingError=aiControlsWrappedAngleRadians((uint16_t)(state->heading-target));
    *velocityError=state->forwardSpeed>=1 ? aiControlsWrappedAngleRadians((uint16_t)(
        vectorAtan2Angle(state->velocity[0],state->velocity[1])-target)) : *headingError;
    return target;
}

void aiControlsClearAngleFilters(AIControls* controls)
{
    driverFilterReset(&controls->headingError,0);driverFilterReset(&controls->velocityHeadingError,0);
}

void aiControlsResetAngleFilters(AIControls* controls)
{
    float heading,velocity;aiControlsMeasureAngles(controls,&heading,&velocity);
    driverFilterReset(&controls->headingError,heading);driverFilterReset(&controls->velocityHeadingError,velocity);
}

void aiControlsClearSpeedFilter(AIControls* controls)
{
    driverFilterReset(&controls->speedError,0);
}

void aiControlsResetSpeedFilter(AIControls* controls)
{
    driverFilterReset(&controls->speedError,fabsf(controls->targetSpeed)-controls->bindings.movement->bindings.state->speed);
}

int32_t aiControlsHandlingMode(const AIControls* controls)
{
    const CarMovement* movement=controls->bindings.movement;
    switch (movement->mode) {
    case 1:return 1;
    case 4:return movement->bindings.ownerMotion->inputCategory==3 ? 4:0;
    case 5:return 2;
    case 6:return 0;
    default:return 3;
    }
}

static int32_t aiControlsUpdateTargetPointOwned(AIControls* controls)
{
    int32_t requiresPhysical=0;
    const VehicleState* state=controls->bindings.movement->bindings.state;
    const int32_t handling=aiControlsHandlingMode(controls);
    float distance;
    if (handling==3 || handling==4)
        distance=maximumFinite(15,state->forwardSpeed*handlingLookAhead[handling]);
    else {
        distance=sampledCurveEvaluate(&lookAheadCurve,state->forwardSpeed);
        if (state->pursuitMode==1) distance*=1.2f;
    }
    float point[4]{0,0,state->position[2],1};
    if (controls->command.count<2) {
        if (state->forwardSpeed<5) driverPointAlongHeading(point,state,distance);
        else driverPointAlongVelocity(point,state,distance);
    } else {
        const auto* movement=controls->bindings.movement;
        const auto* driver=movement && movement->bindings.owner ?
            static_cast<const CarDriver*>(movement->bindings.owner->controller):nullptr;
        const bool sourceRacer=movement && movement->bindings.route &&
            (movement->bindings.route->sourceRoadFlags&2u) &&
            (!movement->bindings.route->nativePreparedPaths || movement->bindings.route->nativePreparedInputVersion>=52u) &&
            driver && driver->kind==CAR_DRIVER_AI;
        const bool sourceTraffic=movement && movement->bindings.route &&
            (movement->bindings.route->sourceRoadFlags&2u) && driver && driver->kind==CAR_DRIVER_TRAFFIC &&
            (!movement->bindings.route->nativePreparedPaths || trafficDriverSourceNavigation58(driver->owner.traffic));
        const bool sourceRacerManeuver=sourceRacer &&
            controls->command.lastSpeedPoint>0 && controls->command.lastSpeedPoint<controls->command.count;
        bool maneuverAhead=false;
        if(sourceRacerManeuver) {
            const int32_t anchor=controls->command.lastSpeedPoint;
            const float* endpoint=controls->command.points[anchor].position;
            const float* previous=controls->command.points[anchor-1].position;
            const float incomingX=endpoint[0]-previous[0],incomingY=endpoint[1]-previous[1];
            maneuverAhead=(endpoint[0]-state->position[0])*incomingX+
                (endpoint[1]-state->position[1])*incomingY>0.0f;
            if(maneuverAhead) {
                // lastSpeedPoint is the target builder's explicit passing
                // endpoint. A sparse following road sample can otherwise
                // put the ordinary lookahead beyond this corner before the
                // car has reached it. Borrow only the maneuver prefix;
                // preserve the command and original lookahead distance.
                DriverCommand prefix=controls->command;prefix.count=anchor+1;
                driverCommandImportedTrafficPointAtDistance(&prefix,state,
                    controls->bindings.clock->worldTimer,distance,point);
            }
        }
        if(!maneuverAhead) {
            if(sourceTraffic || sourceRacer)
                driverCommandImportedTrafficPointAtDistance(&controls->command,state,controls->bindings.clock->worldTimer,distance,point);
            else driverCommandPointAtDistance(&controls->command,state,controls->bindings.clock->worldTimer,distance,point);
        }
    }
    auto* movement=controls->bindings.movement;
    auto* driver=movement && movement->bindings.owner?movement->bindings.owner->Driver():nullptr;
    const auto* route=movement->bindings.route;
    const bool preparedSource=driver && driver->kind==CAR_DRIVER_AI && (route->sourceRoadFlags&2u) &&
        route->nativePreparedPaths && route->nativePreparedInputVersion>=58u;
    const bool preparedTraffic=driver && driver->kind==CAR_DRIVER_TRAFFIC && trafficDriverSourceNavigation58(driver->owner.traffic);
    if(preparedTraffic || (driver && driver->kind==CAR_DRIVER_AI && (preparedSource ||
       (driver->owner.ai->base.sourcePolicy && !route->nativePreparedPaths)))) {
        auto* source=preparedTraffic?&driver->owner.traffic->base:&driver->owner.ai->base;
        if((preparedTraffic || driverAISourcePathUpdate(source)) && source->currentGoal &&
            (driverAIGoalUsesRoad(source->currentGoal->kind) ||
             ((preparedSource || preparedTraffic) && driverAIGoalUsesTarget(source->currentGoal->kind)))) {
            DriverSourcePathView view{};trackSourcePathView(preparedTraffic?&driver->owner.traffic->source.path:&source->sourcePath,&view);
            // The actual command already contains the selected PS2 road
            // goal/lane on authored source geometry. Replacing it with the
            // common source preference erases alternate-lane intent before
            // obstacle scoring and makes distinct native goals converge.
            DriverSourceCorridorRequest request{};request.movement=movement;
            request.simulation=source->environment->simulation;request.path=&view;
            for(int axis=0;axis<3;++axis)request.wanted[axis]=point[axis];
            request.wantedSpeed=controls->targetSpeed;request.horizon=5;
            request.bestPenalty=3;request.wallsPenalty=-30;request.sidePenalty=1;
            request.bodyPenalty=-30;request.carPenalty=-10;request.sideRestrictionPenalty=-6;
            request.nearCarMargin=state->forwardSpeed*.2f*.44703f;request.spikesEnabled=1;
            const auto* world=source->environment->simulation->world;
            request.sideEnabled=world->totalCars>world->thirdGroupEnd;
            if(preparedTraffic) {
                request.horizon=10;request.sidePenalty=-30;request.bodyPenalty=-50;
                request.sideRestrictionPenalty=-15;request.nearCarMargin=50;request.traffic=1;request.sideEnabled=1;
            }
            DriverSourceCorridorResult result{};
            (void)driverLaneSourceCorridor(&request,&result);
            requiresPhysical=result.requiresPhysical;
            if((preparedSource || preparedTraffic)?result.requiresPhysical:controls->command.lastSpeedPoint<0)
                for(int axis=0;axis<3;++axis)point[axis]=result.target[axis];
            // PS2 high-level actions and pace retain ownership of targetSpeed;
            // the source adapter supplies finite road/obstacle geometry only.
        }
    }
    controls->targetPoint[0]=point[0];controls->targetPoint[1]=point[1];
    return requiresPhysical;
}

void aiControlsUpdateTargetPoint(AIControls* controls)
{ (void)aiControlsUpdateTargetPointOwned(controls); }

int32_t aiControlsSourceRequiresPhysics(AIControls* controls)
{ return aiControlsUpdateTargetPointOwned(controls); }

void aiControlsComputePedals(const AIControls* controls,float* throttle,float* brake)
{
    const VehicleState* state=controls->bindings.movement->bindings.state;
    if (fabsf(fabsf(controls->targetSpeed)-state->speed)<=controls->speedTolerance) {
        *throttle=0;*brake=0;return;
    }
    const DriverFilter* filter=&controls->speedError;
    const float derivative=clamp(filter->derivative.value,-2,2);
    const float request=(filter->current*.1f+derivative*.01f)+filter->integral.sum*.02f;
    const CarControls* output=controls->bindings.movement->bindings.controls;
    const float pedal=clamp((output->throttle-output->brake)+clamp(request,-.25f,.25f),-.94f,1);
    if (pedal<0) {*throttle=0;*brake=-pedal;}
    else {*throttle=pedal;*brake=0;}
}

void aiControlsUpdate(AIControls* controls,float elapsed)
{
    CarMovement* movement=controls->bindings.movement;
    VehicleState* state=movement->bindings.state;
    CarControls* output=movement->bindings.controls;
    float currentSteering=(float)output->steeringAngle*.0054931640625f;
    if (currentSteering>180) currentSteering-=360;
    const float interval=maximumFinite(elapsed,.0001f);
    const float signedSpeed=state->forwardSpeed<0 ? -state->speed:state->speed;
    aiControlsUpdateTargetPoint(controls);
    const int32_t frontContact=state->wheelContact[0] || state->wheelContact[1];
    const int32_t rearContact=state->wheelContact[2] || state->wheelContact[3];
    const int32_t handling=aiControlsHandlingMode(controls);
    const int32_t limitedHandling=handling==3 || handling==4;
    float headingError,velocityError;aiControlsMeasureAngles(controls,&headingError,&velocityError);
    int32_t overshoot=0;
    float steering;
    if (frontContact) {
        driverFilterUpdate(&controls->headingError,headingError,elapsed);
        driverFilterUpdate(&controls->velocityHeadingError,velocityError,elapsed);
        const CollisionShape* shape=movement->bindings.ownerMotion->collision->shape;
        for (int32_t index=0;index<shape->contactCount;++index) {
            const CollisionImpact* impact=collisionShapeContactAt(movement->collisionSystem,shape,index);
            if (collisionImpactIsCarPair(impact)) aiControlsResetAngleFilters(controls);
        }
        overshoot=headingError*velocityError<0 ||
            (fabsf(velocityError-headingError)>.0009587380336597562f && fabsf(headingError)>2*fabsf(velocityError));
        const DriverFilter* filter=overshoot || state->forwardSpeed<5 ? &controls->headingError:&controls->velocityHeadingError;
        const float derivative=clamp(filter->derivative.value,-.5f,.5f);
        float p,d,i;
        if (limitedHandling) {p=handlingProportional[handling];d=handlingDerivative[handling];i=handlingIntegral[handling];}
        else {
            p=sampledCurveEvaluate(&proportionalCurve,signedSpeed);
            d=sampledCurveEvaluate(&derivativeCurve,signedSpeed);
            i=sampledCurveEvaluate(&integralCurve,signedSpeed);
            if (state->pursuitMode==1) d*=1.2f;else i*=.5f;
        }
        steering=(-filter->current*p-derivative*d)-filter->integral.sum*i;
    } else steering=-vehicleStateVelocityHeadingDifference(state);
    steering=clamp(steering,-.7853982448577881f,.7853982448577881f);
    float speedError=fabsf(controls->targetSpeed)-state->speed;
    if (fabsf(controls->targetDuration)>.001f) speedError=(speedError/controls->targetDuration)*.3f;
    driverFilterUpdate(&controls->speedError,speedError,elapsed);
    float throttle=0,brake=0;
    int32_t gear;
    if (!rearContact) {gear=1;aiControlsClearSpeedFilter(controls);}
    else if (fabsf(controls->targetSpeed)<2) {gear=-1;brake=1;}
    else if (controls->targetSpeed>0) {
        if (signedSpeed < -7) controls->reverseHysteresis=0;
        else if (signedSpeed > -2) controls->reverseHysteresis=1;
        if (!controls->reverseHysteresis) {gear=-1;brake=.5f;steering=-steering;}
        else {gear=-1;aiControlsComputePedals(controls,&throttle,&brake);}
    } else {
        if (signedSpeed>7) controls->reverseHysteresis=0;
        else if (signedSpeed<2) controls->reverseHysteresis=1;
        if (!controls->reverseHysteresis) {gear=-1;brake=1;}
        else {gear=0;steering=-steering;aiControlsComputePedals(controls,&throttle,&brake);}
    }
    float angleDegrees;
    if (frontContact) {
        const float limit=limitedHandling ? clamp(sampledCurveEvaluate(&steeringLimitCurve,signedSpeed),0,45):45;
        const Car* owner=movement->bindings.owner;
        int32_t steeringModel=owner && owner->driverInfo ? owner->driverInfo->appearance.modelCode:-1;
        if(limitedHandling && movement->frame && movement->frame->environment.world) {
            const auto& bindings=hp2::WorldCarBindings(*movement->frame->environment.world);
            if(bindings.render && bindings.render->cars && steeringModel>=0) {
                steeringModel=bindings.render->cars->OriginalModel(static_cast<size_t>(steeringModel));
            }
        }
        const bool restoredTraffic=limitedHandling && hp2::IsRestoredTrafficModel(steeringModel);
        const float steeringScale=movement->info.steeringRangeDegrees;
        // The previous command is already scaled at output. Undo that scale
        // before rate limiting the restored traffic, so a 1.5x BUS steering
        // range cannot multiply over successive ticks and reverse tire force.
        const float previous=restoredTraffic ?
            clamp(currentSteering/(limit*steeringScale),-1.0f,1.0f):currentSteering/limit;
        float requested=steering/(limit*.01745329424738884f);
        if (restoredTraffic || (!overshoot && limitedHandling)) requested=clamp(requested,-1,1);
        float change=requested-previous;
        if (limitedHandling || !overshoot) {
            float rate=sampledCurveEvaluate(&steeringRateCurve,signedSpeed)*.5f;
            if ((previous>0 && requested<previous) || (previous<0 && previous<requested)) rate+=rate;
            change=clamp(change,-rate*interval,rate*interval);
        }
        angleDegrees=(previous+change)*limit;
        if (limitedHandling) angleDegrees*=steeringScale;
    } else angleDegrees=steering*57.2957763671875f;
    controls->targetDuration-=elapsed;if (controls->targetDuration<0) controls->targetDuration=0;
    output->throttle=controls->enabled ? throttle:0;output->brake=controls->enabled ? brake:0;
    controls->forcedHandbrakeTime-=elapsed;
    if (controls->forcedHandbrakeTime>0 && fabsf(signedSpeed)>8.940545082092285f) {
        output->throttle=0;output->brake=0;output->handbrake=1;
    } else output->handbrake=0;
    output->gearRequest=gear;
    output->steeringAngle=(uint16_t)(convertFloatToInt32(angleDegrees*65536)/360);
}

void aiControlsSetTarget(AIControls* controls,int32_t enabled,float speed,float duration,float tolerance)
{
    controls->enabled=enabled;controls->targetSpeed=speed;controls->targetDuration=duration;controls->speedTolerance=tolerance;
}
void aiControlsSetHandbrakeTime(AIControls* controls,float seconds) {controls->forcedHandbrakeTime=seconds;}
void aiControlsStartHorn(AIControls* controls) {if (controls->bindings.sound && !carSoundStartHorn(controls->bindings.sound)) controls->result=CAR_DRIVER_CAPACITY;}
void aiControlsStopHorn(AIControls* controls) {if (controls->bindings.sound && !carSoundStopHorn(controls->bindings.sound)) controls->result=CAR_DRIVER_CAPACITY;}
int32_t aiControlsHornActive(const AIControls* controls) {return controls->bindings.sound ? carSoundHornActive(controls->bindings.sound):0;}
