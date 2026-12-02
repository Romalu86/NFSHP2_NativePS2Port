#include "indep/inc/Chopper.hpp"
#include "indep/inc/Replay.hpp"

#include "indep/inc/Chopper.hpp"
#include "indep/inc/Chopper.hpp"
#include "indep/inc/Munitions.hpp"
#include "indep/inc/Car.hpp"
#include "indep/inc/Player.hpp"
#include "bware/inc/bWare.hpp"
#include "indep/inc/WorldObject.hpp"
#include "indep/inc/CarSounds.hpp"
#include "indep/inc/RaceParameters.hpp"
#include "indep/inc/EasterEggs.hpp"
#include "bware/inc/bWare.hpp"
#include <array>
#include <memory>
#include <algorithm>
#include <cmath>
#include <limits>
#include <cstdio>

#include <string.h>

#include "indep/inc/CameraMover.hpp"
#include "Chopper.hpp"
#include "TrackRoute.hpp"
#include "Sound3d.hpp"
#include "indep/inc/AICarController.hpp"
#include "indep/inc/TrackRoute.hpp"
#include "indep/inc/eMath.hpp"
#include "bware/inc/bMath.hpp"
#include "bware/inc/bMath.hpp"
#include "indep/inc/TrackPath.hpp"
#include "bware/inc/bMath.hpp"

#include <math.h>

// Native ownership of source+0/+4 and the embedded downwash list. All
// target views point to the SAME World Cars; no vehicle state is copied.
struct ChopperOwnedState {
    WorldObjectRegistry* objects{};
    WorldObject* model{};
    std::unique_ptr<Sound3d> sound;
    ChopperDownwash downwash{};
    ChopperCommands commands{};
    std::array<ChopperTarget,WORLD_MAX_CARS> targets{};
    ~ChopperOwnedState() {
        chopperDownwashDispose(&downwash);
        sound.reset();
        if(model)worldObjectDispose(objects,model);
    }
};

static WorldServicesResult chopperFailure(Chopper* chopper,const char* stage,WorldServicesResult result)
{
    if(result==WORLD_SERVICES_OK)return chopper->result=result;
    const auto* navigation=chopper->environment.navigation;const auto& air=chopper->sourceAir;
    const auto* target=chopper->target;const auto* munitions=chopper->environment.munitions;
    char detail[1024]{};
    std::snprintf(detail,sizeof(detail),
        "stage=%s result=%d phase=%d movement=%d position=(%.6f,%.6f,%.6f) ground=%.6f horizontal=%.6f vertical=%.6f profile=%d drops=%d/%d target_car=%d target_driver=%d target_distance=%.6f air_valid=%d air_previous=%d:%d air_current=%d:%d:%d:%.9g air_next=%d:%d munition_result=%d effect_result=%d",
        stage,static_cast<int>(result),chopper->phase,chopper->movementMode,chopper->position[0],chopper->position[1],chopper->position[2],
        chopper->groundHeight,chopper->horizontalSpeed,chopper->verticalVelocity,chopper->attackProfile,chopper->drops,chopper->totalDrops,
        target&&target->car?target->car->driverNumber:-1,target&&target->driver?static_cast<int>(target->driver->kind):-1,chopper->targetDistance,
        aerialNavigationSourceCursorValid(navigation,&air),air.previousSection,air.previousDirection,air.currentSection,air.currentDirection,
        air.currentSegment,air.fraction,air.nextSection,air.nextDirection,munitions?static_cast<int>(munitions->result):-1,
        munitions&&munitions->bindings.effects?static_cast<int>(munitions->bindings.effects->result):-1);
    hp2::platform::RecordSessionEvent("chopper.failure",detail);std::fprintf(stderr,"CHOPPER_FAILURE %s\n",detail);
    return chopper->result=result;
}

static bool chopperUsesSourceAir(const Chopper* chopper)
{
    const auto* navigation=chopper->environment.navigation;
    return navigation && !navigation->count && navigation->sourceSectionCount &&
        navigation->sourceGroundRoute && navigation->sourceGroundRoute->nativePreparedPaths &&
        (navigation->sourceGroundRoute->sourceRoadFlags&2u);
}

static bool chopperUsesFlightSupport28(const Chopper* chopper)
{
    return chopperUsesSourceAir(chopper) &&
        chopper->environment.route->nativePreparedInputVersion>=28u &&
        chopper->environment.route->nativePreparedInputVersion<35u;
}

static bool chopperUsesSourceTarget32(const Chopper* chopper)
{
    return chopperUsesSourceAir(chopper) &&
        chopper->environment.route->nativePreparedInputVersion>=32u &&
        chopper->environment.route->nativePreparedInputVersion<35u;
}

static bool chopperUsesSourceTarget33(const Chopper* chopper)
{
    return chopperUsesSourceAir(chopper) &&
        chopper->environment.route->nativePreparedInputVersion>=33u &&
        chopper->environment.route->nativePreparedInputVersion<35u;
}

static bool chopperUsesSourceTarget34(const Chopper* chopper)
{
    return chopperUsesSourceAir(chopper) &&
        chopper->environment.route->nativePreparedInputVersion>=34u &&
        chopper->environment.route->nativePreparedInputVersion<35u;
}

static bool chopperUsesSourceOwner35(const Chopper* chopper)
{
    return chopperUsesSourceAir(chopper) &&
        chopper->environment.route->nativePreparedInputVersion>=35u;
}

static bool chopperUsesNativeSourcePaths36(const Chopper* chopper)
{
    return chopperUsesSourceOwner35(chopper) &&
        chopper->environment.route->nativePreparedInputVersion>=36u;
}

static bool chopperUsesSourceFlight37(const Chopper* chopper)
{
    return chopperUsesSourceOwner35(chopper) &&
        chopper->environment.route->nativePreparedInputVersion>=37u;
}

static bool chopperUsesSourceHeight38(const Chopper* chopper)
{
    return chopperUsesSourceOwner35(chopper) &&
        chopper->environment.route->nativePreparedInputVersion>=38u;
}

static bool chopperUsesSourceGround39(const Chopper* chopper)
{
    return chopperUsesSourceOwner35(chopper) &&
        chopper->environment.route->nativePreparedInputVersion>=39u;
}

static bool chopperUsesSourceControls40(const Chopper* chopper)
{
    return chopperUsesSourceOwner35(chopper) &&
        chopper->environment.route->nativePreparedInputVersion>=40u;
}

static bool chopperUsesSourceAttack44(const Chopper* chopper)
{
    return chopperUsesSourceFlight37(chopper) &&
        chopper->environment.route->nativePreparedInputVersion>=44u;
}

// A native ground workstation must also be reachable on its authored PHG
// path. Reuse PAL's30m arrival and this station's actual road half-widths;
// never steer the aircraft off the airborne path to reach a ground node.
static bool chopperSourceAttackStation44(const Chopper* chopper,const CarRecoveryPose* pose)
{
    AerialSourceProjection station{};
    if(!pose || !aerialNavigationSourceProject(chopper->environment.navigation,pose->position,&station))return false;
    const auto* navigation=chopper->environment.navigation;
    if(!aerialNavigationSourceCursorValid(navigation,&chopper->sourceAir) ||
        navigation->sourceComponents[station.section]!=navigation->sourceComponents[chopper->sourceAir.currentSection])return false;
    const float x=station.position[0]-pose->position[0],y=station.position[1]-pose->position[1];
    const float lateral=x*pose->direction[1]-y*pose->direction[0];
    return x*x+y*y<30.0f*30.0f && lateral>-pose->halfWidths[0] && lateral<pose->halfWidths[1];
}

// AIRacers.ini entity35:230mph; ai_profile_ini::profile_speed multiplies
// by this exact float. This is the PC flight profile, not PAL's100m/s cap.
static constexpr float chopperSourceSpeedLimit40=230.0f*0.44703f;

static const TerrainSurface* chopperSourceBoundary40(const Chopper* chopper)
{
    if(!chopperUsesSourceControls40(chopper))return nullptr;
    const auto* movement=hp2::WorldCarBindings(*chopper->environment.world).movement;
    const auto* players=movement && movement->feedback?movement->feedback->players:nullptr;
    const auto* player=players?players->playersByNumber[0]:nullptr;
    hp2::Require(player && player->car && player->car->bindings.environment,
        "PC flight has no original player0 boundary context");
    return player->car->bindings.environment->contact.terrain;
}

static float chopperSourceElevation42(Chopper* chopper,TerrainSurface* surface,const float point[4],
    int32_t* material,bool* found,bool updateWindow)
{
    if(chopper->environment.route->nativePreparedInputVersion>=42u) {
        // PC's global player window is a streaming implementation detail.
        // A native PS2 pursuit may keep this actor alive after P1 leaves
        // those three compartments. Retain the source floor rules/order,
        // but query the aircraft's own finite world context and cached layer.
        terrainImportedBoundaryUpdate(surface,point,static_cast<int32_t>(surface->importedBoundaryForward));
        return terrainSurfaceImportedFlightElevation(surface,point,material,nullptr,found,false,surface);
    }
    return terrainSurfaceImportedFlightElevation(surface,point,material,nullptr,found,updateWindow,
        chopperSourceBoundary40(chopper));
}

static void chopperSourceStationPoint36(const Chopper* chopper,float point[3])
{
    std::copy_n(chopper->departure.pose->position,3,point);
    if(chopperUsesNativeSourcePaths36(chopper)) {
        AerialSourceProjection station{};
        hp2::Require(aerialNavigationSourceProject(chopper->environment.navigation,point,&station)!=0,
            "Native helicopter station has no authored airborne path");
        std::copy_n(station.position,3,point);
    }
}

static int32_t chopperSourceSegmentClear(const Chopper* chopper,const float from[3],const float to[3])
{
    if(chopperUsesSourceOwner35(chopper))
        return aerialNavigationSourceSegmentClearInContext(chopper->environment.navigation,&chopper->terrain,from,to);
    return aerialNavigationSourceSegmentClear(chopper->environment.navigation,from,to);
}

static int32_t chopperUpdateSourceAir(Chopper* chopper)
{
    const auto* navigation=chopper->environment.navigation;auto& cursor=chopper->sourceAir;
    if(!aerialNavigationSourceCursorValid(navigation,&cursor))return 0;
    if(cursor.nextSection==cursor.currentSection && cursor.nextDirection==-cursor.currentDirection) {
        // construct_route derives the direction from actual horizontal
        // heading. Here that rebind is restricted to the authored terminal
        // self-link, so an ordinary native turn cannot reverse a live route.
        const auto& section=navigation->sourceSections[cursor.currentSection];
        const auto& a=navigation->sourceNodes[section.firstNode+cursor.currentSegment];
        const auto& b=navigation->sourceNodes[section.firstNode+cursor.currentSegment+1];
        const float unit[2]={1,0};float forward[2];chopperRotate2(forward,unit,chopper->yaw);
        const int direction=forward[0]*(b.position[0]-a.position[0])+forward[1]*(b.position[1]-a.position[1])<0?-1:1;
        if(direction!=cursor.currentDirection) {
            std::swap(cursor.previousSection,cursor.nextSection);
            std::swap(cursor.previousDirection,cursor.nextDirection);
            cursor.previousDirection=-cursor.previousDirection;cursor.nextDirection=-cursor.nextDirection;
            cursor.currentDirection=direction;
        }
    }
    return aerialNavigationSourceUpdate(navigation,chopper->position,&cursor);
}

static bool chopperSourceCruiseHeight(const Chopper* chopper,const float point[2],float& height)
{
    const bool nativeWork=chopper->phase==4 &&
        chopper->environment.route->nativePreparedInputVersion<30u;
    if(!chopperUsesSourceAir(chopper) || chopper->phase==3 || nativeWork ||
        chopper->phase==5 || chopper->phase==6 || chopper->sourceAirTransit)return false;
    // Native30 phase4 may still be travelling on the authored PHG graph.
    // It needs that graph's vertical operand as well as its XY operand.
    // Direct work has sourceAirTransit2 and therefore retains its actual
    // low native work sheet; component transit1 also has no PHG owner.
    AerialSourceProjection owner{};
    if(!aerialNavigationSourceOwnedSample(chopper->environment.navigation,&chopper->sourceAir,point,&owner))return false;
    height=owner.position[2]-3.0f;return true;
}

static bool chopperSourceAttackHasDirectFlight(const Chopper* chopper,const float destination[3],float* minimumHeight=nullptr)
{
    // The native work station is an air destination, not an instruction to
    // drive every bend of its ground road. Use it directly only when the
    // complete existing9m probe corridor clears the actual finite geometry;
    // otherwise retain PHG routing around the obstacle. No speed/attack
    // coefficient or speculative floor is introduced by this admission.
    auto* navigation=chopper->environment.navigation;float endHeight;
    if(!aerialNavigationSourcePhysicalQuery(navigation,destination,&endHeight,nullptr))return false;
    const float dx=destination[0]-chopper->position[0],dy=destination[1]-chopper->position[1];
    const float distance=std::hypot(dx,dy);if(!(distance>0)) {
        if(minimumHeight)*minimumHeight=endHeight;
        return true;
    }
    const float nx=-dy/distance*4.5f,ny=dx/distance*4.5f;
    for(const int side:{-1,1}) {
        const float point[2]{destination[0]+side*nx,destination[1]+side*ny};float support;
        if(aerialNavigationSourcePhysicalQuery(navigation,point,&support,nullptr))endHeight=std::max(endHeight,support);
    }
    const bool risingLeg=chopper->environment.route->nativePreparedInputVersion>=30u;
    // Native30 admits a CLIMBABLE finite air leg, not only a horizontal
    // plane that is already above its most distant mountain. The native
    //25m/s vertical bound and100m/s horizontal bound give a stable worst-
    //arrival slope. Using the maximum speed also keeps an admitted leg
    //valid as the unchanged native controller accelerates towards it.
    // Native29 preserves its released horizontal-plane admission.
    const float rise=risingLeg?25.0f/100.0f:0.0f;
    const float admittedHeight=risingLeg?chopper->position[2]:std::max(chopper->position[2],endHeight);
    float corridorHeight=endHeight-rise*distance;
    for(const int side:{-1,0,1}) {
        const float from[2]={chopper->position[0]+side*nx,chopper->position[1]+side*ny};
        const float to[2]={destination[0]+side*nx,destination[1]+side*ny};AerialSupportSweep support{};
        if(aerialNavigationSourceSweep(navigation,from,to,rise,&support)) {
            if(admittedHeight<support.requiredHeight)return false;
            corridorHeight=std::max(corridorHeight,support.requiredHeight);
        }
    }
    if(minimumHeight)*minimumHeight=corridorHeight;
    return true;
}

static bool chopperSourceFlightHeight(Chopper* chopper,const float point[2],float& height,
    AerialSupportSweep* ahead)
{
    auto* navigation=chopper->environment.navigation;
    bool found=aerialNavigationSourcePhysicalQuery(navigation,point,&height,nullptr)!=0;
    if(!found && chopper->sourceAirTransit) {
        // A gap in wheel/render support does not make free air impassable.
        // Keep this aircraft's actual altitude during native road transit;
        // do not borrow the distant component's obsolete cruise height.
        height=chopper->position[2];found=true;
    }
    // No SIM/opaque floor is not an obstacle in authored airspace. This is
    // the retained air path's flight height, never a fabricated ground face.
    if(!found && !chopper->sourceAirTransit) {
        AerialSourceProjection owner{};
        if(aerialNavigationSourceOwnedSample(navigation,&chopper->sourceAir,point,&owner)) {
            height=owner.position[2]-3.0f;found=true;
        }
    }
    float cruise;
    if(chopperSourceCruiseHeight(chopper,point,cruise)) {
        height=found?std::max(height,cruise):cruise;found=true;
    }
    const float speed=std::max(chopper->horizontalSpeed,0.0f);
    // Direct-leg admission uses the native maximum100m/s. Its clearance
    // preview must use that same arrival bound:25/currentSpeed lowered a
    // distant roof's target while braking and raised it again on acceleration
    // despite an unchanged flight leg. Legacy recordings retain that policy.
    const float previewSpeed=chopper->environment.route->nativePreparedInputVersion>=31u?100.0f:speed;
    const float climbPerDistance=speed>0.0f?25.0f/previewSpeed:0.0f;
    const float brake=-chopperMinimumAcceleration(chopper);
    // Use the existing100m/s flight bound for a stable spatial domain.
    // Shrinking this set when braking can remove the very roof that caused
    // braking, alternating ascent/descent and keeping the aircraft crawling.
    const float horizon=chopperPlanningLookahead(chopper)+100.0f*100.0f/(2.0f*brake);
    const float sideUnit[2]={0,4.5f};float lateral[2];chopperRotate2(lateral,sideUnit,chopper->yaw);
    const float backUnit[2]={4.5f,0};float bodyBack[2];chopperRotate2(bodyBack,backUnit,chopper->yaw);
    bool swept=false;AerialSupportSweep required{};
    const auto admit=[&](AerialSupportSweep sample,float distance,bool footprint) {
        if(!footprint && speed>0.0f)sample.requiredHeight-=climbPerDistance*distance;
        if(footprint || chopper->phase!=4 || speed>0.0f) {
            // A future roof is not the aircraft's height at the beginning of
            // the leg. Sweep already subtracts the native25m/s climb that is
            // available before reaching that face. Retaining maximumHeight
            // here raised the whole approach to a distant summit, then left
            // no native close-work interval below the10m drop gate.
            // Native29 recordings retain that released height operand.
            const float now=chopper->environment.route->nativePreparedInputVersion>=30u && !footprint?
                sample.requiredHeight:sample.maximumHeight;
            height=found?std::max(height,now):now;found=true;
        }
        if(!swept || required.requiredHeight<sample.requiredHeight)required=sample;
        swept=true;
    };
    // Preview the actual authored turn, not a long ray through a mountain
    // which the PHG route already goes around. Sampling uses the existing
    // native planning distance; no aircraft/cursor transform is changed.
    std::array<std::array<float,2>,6> path{};path[0]={point[0],point[1]};size_t points=1;bool routed=false;
    float destination[3]{};
    const bool attackAirTransit=chopper->environment.route->nativePreparedInputVersion>=29u &&
        chopper->phase==4 && chopper->departure.pose &&
        (chopper->environment.route->nativePreparedInputVersion>=30u ||
         std::hypot(chopper->departure.pose->position[0]-point[0],chopper->departure.pose->position[1]-point[1])>=chopperPlanningLookahead(chopper));
    float directMinimum=0;
    const bool attackDirect=attackAirTransit && chopperSourceAttackHasDirectFlight(chopper,chopper->departure.pose->position,&directMinimum);
    // Guidance commits a direct work leg on its native10Hz cadence. A
    // per-step clearance recheck may reject it before that next decision;
    // this does not turn the current leg into an unrelated yaw ray. Keep
    // previewing its actual destination until guidance rebinds the route.
    // The finite sweep/step constraint still brakes or holds below a roof.
    const bool committedDirect=chopper->environment.route->nativePreparedInputVersion>=31u &&
        attackAirTransit && chopper->sourceAirTransit==2;
    const bool previewDirect=attackDirect || committedDirect;
    if(attackDirect) {
        // Admission and vertical planning must describe the SAME cleared
        // corridor. Descending below the admitted leg's actual support made
        // the next plan reject that leg and brake on PHG, then climb back
        // into direct admission again. Keep its finite geometric minimum
        // until the native close-work handoff; this is not a cruise-height
        // policy and does not alter the native ascent/descent rates.
        height=found?std::max(height,directMinimum):directMinimum;found=true;
    }
    if(chopper->environment.route->nativePreparedInputVersion>=29u && chopper->phase!=0 && (!attackAirTransit || previewDirect)) {
        // The attack/reposition controller owns a native ROAD destination,
        // not a PHG cruise destination or a straight continuation of yaw.
        // Looking a full braking horizon along yaw climbs a neighbouring
        // mountainside even when the native goal turns/stops before it.
        // Preview that same finite road goal; the integrated-step sweep
        // still guards the actual movement when the next goal changes.
        float goal[3]{point[0],point[1],-1};
        if(previewDirect) {
            goal[0]=chopper->departure.pose->position[0];goal[1]=chopper->departure.pose->position[1];
        } else if(chopper->phase==4 || chopper->phase==1)
            chopperPlanPathGoal(chopper,goal,&chopper->departure,1);
        else if(chopper->phase==2) {
            goal[0]=chopper->departure.pose->position[0];goal[1]=chopper->departure.pose->position[1];
        }
        if(goal[0]!=point[0] || goal[1]!=point[1])path[points++]={goal[0],goal[1]};
        routed=true;
    }
    if((chopper->phase==0 || (attackAirTransit && !previewDirect)) && !chopper->sourceAirTransit && chopper->target && chopper->target->movement) {
        const auto* target=chopper->target->movement->bindings.state;
        if(attackAirTransit)std::copy_n(chopper->departure.pose->position,3,destination);
        else {
            destination[0]=target->position[0]+.3f*target->velocity[0];
            destination[1]=target->position[1]+.3f*target->velocity[1];destination[2]=target->position[2];
        }
        AerialSourceProjection targetOwner{};const bool targetProjected=aerialNavigationSourceProject(navigation,destination,&targetOwner)!=0;
        bool routeFinished=false;
        for(unsigned step=1;step<=4;++step) {
            auto cursor=chopper->sourceAir;AerialSourceProjection goal{};
            const float distance=std::min(horizon,step*chopperPlanningLookahead(chopper));
            if(aerialNavigationSourcePlanPursuit(navigation,&cursor,destination,distance,&goal)!=AERIAL_SOURCE_PLAN_PLANNED)break;
            routed=true;
            if(chopper->environment.route->nativePreparedInputVersion>=30u && speed>0.0f) {
                // The source PC path target carries XYZ (then subtracts3m),
                // not just a horizontal waypoint. Preview its authored rise
                // over the SAME native planning leg, accounting for the25m/s
                // vertical travel available before reaching that sample.
                const float profile=goal.position[2]-3.0f-climbPerDistance*distance;
                height=found?std::max(height,profile):profile;found=true;
            }
            routeFinished=targetProjected && goal.section==targetOwner.section && goal.arcDistance==targetOwner.arcDistance;
            if(goal.position[0]!=path[points-1][0] || goal.position[1]!=path[points-1][1])path[points++]={goal.position[0],goal.position[1]};
            if(distance==horizon)break;
        }
        if(routed && routeFinished && points<path.size())path[points++]={destination[0],destination[1]};
    }
    if(!routed) {
        const float unit[2]={horizon,0};float forward[2];chopperRotate2(forward,unit,chopper->yaw);
        path[points++]={point[0]+forward[0],point[1]+forward[1]};
    }
    float travelled=0;
    for(size_t segment=1;segment<points && travelled<horizon;++segment) {
        const auto& a=path[segment-1];const auto& b=path[segment];
        const float dx=b[0]-a[0],dy=b[1]-a[1],length=std::hypot(dx,dy);if(!(length>0))continue;
        const float span=std::min(length,horizon-travelled),nx=-dy/length*4.5f,ny=dx/length*4.5f;
        for(const int side:{-1,0,1}) {
            const float from[2]={a[0]+side*nx,a[1]+side*ny};
            const float to[2]={from[0]+dx/length*span,from[1]+dy/length*span};AerialSupportSweep sample{};
            if(aerialNavigationSourceSweep(navigation,from,to,climbPerDistance,&sample))admit(sample,travelled,false);
        }
        travelled+=span;
    }
    // The complete current native probe footprint remains local even when
    // the planned path turns. Do not descend while the tail is above a roof.
    for(const int side:{-1,0,1}) {
        const float rear[2]={point[0]+side*lateral[0]-bodyBack[0],point[1]+side*lateral[1]-bodyBack[1]};
        const float front[2]={point[0]+side*lateral[0]+bodyBack[0],point[1]+side*lateral[1]+bodyBack[1]};AerialSupportSweep sample{};
        if(aerialNavigationSourceSweep(navigation,rear,front,0.0f,&sample))admit(sample,0,true);
    }
    if(ahead) {
        if(swept)*ahead=required;
        else ahead->requiredHeight=-std::numeric_limits<float>::infinity();
    }
    return found;
}

static bool chopperSourceTargetHeight32(Chopper* chopper,const float point[2],float& height);

static void chopperClampSourceCruiseAscent(Chopper* chopper,const float point[2])
{
    if(chopperUsesSourceOwner35(chopper))return;
    if(chopper->phase==3 || chopper->phase==4 || chopper->phase==5 || chopper->phase==6)return;
    if(chopperUsesSourceTarget32(chopper)) {
        float required;
        if(chopperSourceTargetHeight32(chopper,point,required) && chopper->position[2]>=required) {
            chopper->position[2]=required;chopper->verticalVelocity=0.0f;
        }
        return;
    }
    if(chopperUsesFlightSupport28(chopper)) {
        float required;
        if(chopperSourceFlightHeight(chopper,point,required,nullptr) && chopper->position[2]>=required) {
            chopper->position[2]=required;chopper->verticalVelocity=0.0f;
        }
        return;
    }
    float cruise,support;
    if(chopperSourceCruiseHeight(chopper,point,cruise) &&
        aerialNavigationQuery(chopper->environment.navigation,point,&support,nullptr) && cruise>support &&
        chopper->position[2]>=cruise) {
        chopper->position[2]=cruise;chopper->verticalVelocity=0.0f;
    }
}

static bool chopperSourceContactMinimum33(Chopper* chopper,const float point[2],float& height)
{
    if(chopperUsesSourceOwner35(chopper)) {
        // PC contact keeps one signed SIM floor/layer/compartment owner for
        // this aircraft. A cached floor can lie ABOVE a penetrating body;
        // do not reinterpret it as a roof or jump to an unrelated lower SIM.
        // Future station/candidate queries borrow the same logical context
        // and retain their own polygon references, never advancing it.
        const float query[4]{point[0],point[1],chopperUsesSourceGround39(chopper)?chopper->position[2]:chopper->groundHeight,0};bool found=false;
        hp2::ScopedTerrainSurface borrowed(&chopper->terrain);
        // Move evaluates tentative position in-place before its admission.
        // Even equal point==position therefore must not advance the live
        // physical window until the actual step's RefreshGround succeeds.
        TerrainSurface* surface=borrowed.Get();
        // Retain the source contact's cached polygon while its actual owner
        // is alive. The query binds its own decoded reference before use;
        // parent interest/cache selection is never mutated by this preview.
        if(chopperUsesSourceGround39(chopper))surface->lastGround=chopper->terrain.lastGround;
        const float ground=chopperUsesSourceGround39(chopper) ?
            chopperSourceElevation42(chopper,surface,query,nullptr,&found,false) :
            terrainSurfaceElevationInWindow(surface,query,nullptr,nullptr,&found);
        if(found){height=ground+5.5f;return true;}
        if(chopperUsesSourceControls40(chopper)) {
            if(chopper->environment.route->nativePreparedInputVersion>=43u) {
                const float body[3]{point[0],point[1],chopper->position[2]};AerialSupportSweep contact{};
                if(aerialNavigationSourceContactBelow(chopper->environment.navigation,body,&contact)) {
                    height=contact.supportHeight;return true;
                }
            }
            return false;
        }
        const float body[3]{point[0],point[1],chopper->position[2]};AerialSupportSweep contact{};
        if(!aerialNavigationSourceContactBelowInContext(chopper->environment.navigation,surface,body,&contact))return false;
        height=contact.supportHeight;return true;
    }
    if(chopperUsesSourceTarget34(chopper)) {
        const float body[3]{point[0],point[1],chopper->position[2]};AerialSupportSweep contact{};
        if(!aerialNavigationSourceContactBelow(chopper->environment.navigation,body,&contact))return false;
        height=contact.supportHeight;return true;
    }
    // PC body+484 is an actual contact distance BELOW the body, not the
    // highest render triangle anywhere above this XY column.
    const float query[4]{point[0],point[1],chopper->position[2],0};bool found=false;
    struct TemporarySurface {TerrainSurface value{};bool initialized{};
        ~TemporarySurface(){if(initialized)terrainSurfaceDispose(&value);}} temporary;
    TerrainSurface* surface=&chopper->terrain;
    if(point[0]!=chopper->position[0] || point[1]!=chopper->position[1]) {
        terrainSurfaceInitialize(&temporary.value,chopper->terrain.topology);temporary.initialized=true;
        surface=&temporary.value;
    }
    const float ground=terrainSurfaceElevation(surface,query,nullptr,nullptr,&found);
    if(!found || ground>chopper->position[2])return false;
    height=ground+5.5f;return true;
}

static bool chopperSourceCurrentHeight34(const Chopper* chopper,const float point[2],float& height)
{
    if(!chopperUsesSourceTarget34(chopper) || chopper->sourceAirTransit ||
            chopper->phase==3 || chopper->phase==5 || chopper->phase==6)return false;
    AerialSourceProjection current{};
    if(!aerialNavigationSourceOwnedSample(chopper->environment.navigation,&chopper->sourceAir,point,&current))return false;
    height=current.position[2]-3.0f;return true;
}

static bool chopperSourceTargetHeight33(Chopper* chopper,const float point[2],float& height)
{
    const bool target=chopper->sourceClimbTarget!=std::numeric_limits<float>::lowest();
    if(target)height=chopper->sourceClimbTarget;
    float current;const bool onPath=chopperSourceCurrentHeight34(chopper,point,current);
    // Source lookahead may already be downhill beyond the current summit.
    // Native25m/s flight must still occupy the CURRENT authored PHG height;
    // a future lower sample cannot move its body below this route profile.
    if(onPath)height=target?std::max(height,current):current;
    float minimum;const bool contact=chopperSourceContactMinimum33(chopper,point,minimum);
    if(contact)height=(target || onPath)?std::max(height,minimum):minimum;
    if(chopper->phase==4 && chopper->sourceAirTransit==2 && contact)height=minimum;
    return target || onPath || contact;
}

static bool chopperSourceTargetHeight32(Chopper* chopper,const float point[2],float& height)
{
    if(chopperUsesSourceTarget33(chopper))return chopperSourceTargetHeight33(chopper,point,height);
    // One guidance-owned target, sampled from the actual PC PHG XYZ (minus
    // its source3m offset), or the native attack's current physical sheet.
    // The current finite body footprint is a safety minimum, not another
    // route destination. No future summit/yaw ray is accumulated here.
    bool found=aerialNavigationSourcePhysicalQuery(chopper->environment.navigation,point,&height,nullptr)!=0;
    if(chopper->sourceClimbTarget!=std::numeric_limits<float>::lowest()) {
        height=found?std::max(height,chopper->sourceClimbTarget):chopper->sourceClimbTarget;
        found=true;
    }
    const float sideUnit[2]{0,4.5f},backUnit[2]{4.5f,0};float lateral[2],back[2];
    chopperRotate2(lateral,sideUnit,chopper->yaw);chopperRotate2(back,backUnit,chopper->yaw);
    for(const int side:{-1,0,1}) {
        const float from[2]{point[0]+side*lateral[0]-back[0],point[1]+side*lateral[1]-back[1]};
        const float to[2]{point[0]+side*lateral[0]+back[0],point[1]+side*lateral[1]+back[1]};AerialSupportSweep support{};
        if(aerialNavigationSourceSweep(chopper->environment.navigation,from,to,0.0f,&support)) {
            height=found?std::max(height,support.maximumHeight):support.maximumHeight;found=true;
        }
    }
    return found;
}

static void chopperPrepareSourceVertical(Chopper* chopper,const float point[2],float elapsed,float* preparedHeight=nullptr)
{
    // Native35 supplies sheet data to PAL Move, without a second controller.
    if(chopperUsesSourceOwner35(chopper))return;
    if(!chopperUsesSourceAir(chopper) || chopper->phase==3 || chopper->phase==5 || chopper->phase==6)return;
    if(chopperUsesSourceTarget32(chopper)) {
        float height;if(!chopperSourceTargetHeight32(chopper,point,height))return;
        if(preparedHeight)*preparedHeight=height;
        // Preserve the native25m/s ascent/descent and Move's endpoint clamp.
        // Guidance owns the retained height; presentation/physical substeps
        // cannot replace it with different PHG/direct/future-ray policies.
        if(height>chopper->position[2])chopper->verticalVelocity=25.0f;
        else if(height<chopper->position[2])chopper->verticalVelocity=-25.0f;
        else chopper->verticalVelocity=0.0f;
        return;
    }
    if(chopperUsesFlightSupport28(chopper)) {
        float height;AerialSupportSweep ahead{};
        if(!chopperSourceFlightHeight(chopper,point,height,&ahead))return;
        if(chopper->environment.route->nativePreparedInputVersion>=30u) {
            // This support belongs to the CURRENT native/PHG flight leg.
            // A previous leg's summit must not survive a change of work
            // station and force a climb after the aircraft has left it.
            // The stable spatial sweep and actual-step constraint still
            // protect every intervening roof; no vertical rate is changed.
            chopper->sourceClimbTarget=height>chopper->position[2]?height:std::numeric_limits<float>::lowest();
        } else {
            if(chopper->sourceClimbTarget>chopper->position[2])height=std::max(height,chopper->sourceClimbTarget);
            else chopper->sourceClimbTarget=std::numeric_limits<float>::lowest();
            if(height>chopper->position[2])chopper->sourceClimbTarget=std::max(height,chopper->sourceClimbTarget);
        }
        if(preparedHeight)*preparedHeight=height;
        const float difference=height-chopper->position[2];
        chopper->verticalVelocity=difference>0.0f?25.0f:difference<0.0f?-25.0f:0.0f;
        // This integration step already supplies25*dt of upward travel.
        // Requiring its start height to match a rising roof exactly would
        // reapply full braking for harmless sub-step/F32 height differences.
        if(chopper->horizontalSpeed>0.0f && ahead.requiredHeight>chopper->position[2]+25.0f*elapsed)
            chopper->forwardAcceleration=chopperMinimumAcceleration(chopper);
        return;
    }
    float support;
    if(!aerialNavigationQuery(chopper->environment.navigation,point,&support,nullptr))return;
    // Work height belongs to the existing native attack sheet. Cruise
    // height is a separate PHG operand; rate-limit only that authored part.
    if(chopper->phase==4) {
        if(support<chopper->position[2] && chopper->verticalVelocity>=0.0f)chopper->verticalVelocity=-25.0f;
    } else {
        float cruise;
        if(chopperSourceCruiseHeight(chopper,point,cruise) && cruise>support) {
            const float difference=cruise-chopper->position[2];
            if(difference*chopper->verticalVelocity<0.0f || (chopper->verticalVelocity==0.0f && difference!=0.0f))
                chopper->verticalVelocity=difference>0.0f?25.0f:-25.0f;
        } else chopper->verticalVelocity=0.0f;
    }
}

static int32_t chopperNavigationQuery(Chopper* chopper,const float point[2],float* height,
    uint32_t* flags)
{
    auto* navigation=chopper->environment.navigation;
    if(chopperUsesSourceOwner35(chopper)) {
        // Data boundary: the native flight/attack lifecycle consumes the
        // same HeliSheet height/flags contract as on the PS2 courses.
        float sheetHeight=0.0f;
        bool physical=chopper->phase==3 ?
            aerialNavigationQuery(navigation,point,&sheetHeight,flags)!=0 :
            chopperSourceContactMinimum33(chopper,point,sheetHeight);
        if(physical && chopperUsesSourceHeight38(chopper) && chopper->phase!=3 && chopper->phase!=5 &&
            !(chopper->position[2]-(sheetHeight-5.5f)>0.0f))physical=false;
        if(flags && chopper->phase!=3)*flags=physical?0u:1u;
        AerialSourceProjection sample{};
        const bool flight37=chopperUsesSourceFlight37(chopper);
        const bool transit=flight37 ? chopper->phase!=3 && chopper->phase!=6 : chopperUsesNativeSourcePaths36(chopper) ?
            chopper->phase!=3 && chopper->phase!=6 && !(chopper->phase==4 && chopper->sourceAirTransit==2) :
            (chopper->phase==0 || chopper->phase==1 || chopper->phase==2 || chopper->phase==4) &&
                chopper->sourceAirTransit!=2;
        const float query[3]{point[0],point[1],chopper->position[2]};
        const bool onAirPath=transit && (flight37 ?
            aerialNavigationSourceOwnedPosition(navigation,&chopper->sourceAir,query,&sample) :
            aerialNavigationSourceOwnedSample(navigation,&chopper->sourceAir,point,&sample));
        if(onAirPath) {
            const float authored=flight37 && chopper->phase!=5 && std::isfinite(chopper->sourceClimbTarget) &&
                chopper->sourceClimbTarget!=std::numeric_limits<float>::lowest() ?
                    chopper->sourceClimbTarget : sample.position[2]-3.0f;
            sheetHeight=physical?std::max(sheetHeight,authored):authored;
        }
        // Remote native departure probes cannot borrow the aircraft's local
        // physical window as their zone catalogue. Use the selected source
        // road ribbon here; actual releases additionally require a finite floor.
        if(flight37 && flags)*flags=aerialNavigationSourceRoadQuery(navigation,point,nullptr)?0u:1u;
        if(!physical && !onAirPath)return 0;
        if(height)*height=sheetHeight;
        return 1;
    }
    if(chopperUsesSourceTarget33(chopper) && chopper->phase!=3) {
        auto found=aerialNavigationQuery(navigation,point,nullptr,flags);
        if(!found && std::hypot(point[0]-chopper->position[0],point[1]-chopper->position[1])<=chopperPlanningLookahead(chopper) &&
            aerialNavigationSourceCursorValid(navigation,&chopper->sourceAir)) {
            found=1;if(flags)*flags=1u;
        }
        if(found && chopperUsesSourceTarget34(chopper) && chopper->phase==5) {
            // PAL LeaveCorridor uses the physical work sheet for its+150
            // exit, and flag2 to move along the road until ascent is clear.
            // A previous PHG cruise target cannot own either operand.
            float minimum;
            if(height)*height=chopperSourceContactMinimum33(chopper,point,minimum)?minimum:chopper->groundHeight+5.5f;
            if(flags) {
                const float from[3]{point[0],point[1],chopper->position[2]};
                const float to[3]{point[0],point[1],chopper->position[2]+150.0f};
                if(!chopperSourceSegmentClear(chopper,from,to))*flags|=2u;
            }
        } else if(found && height && !chopperSourceTargetHeight33(chopper,point,*height))return 0;
        return found;
    }
    const bool physicalQuery=chopperUsesFlightSupport28(chopper) && height && chopper->phase!=3;
    const auto found=physicalQuery ?
        aerialNavigationSourcePhysicalQuery(navigation,point,height,flags) : aerialNavigationQuery(navigation,point,height,flags);
    if(found && flags && !physicalQuery && chopperUsesSourceAir(chopper) &&
        chopper->environment.route->nativePreparedInputVersion>=30u &&
        !aerialNavigationSourcePhysicalQuery(navigation,point,nullptr,nullptr)) {
        // The imported AIP width ribbon is valid navigation, but is not an
        // actual finite surface from which native AttackGoal can drop. Bind
        // the existing no-attack flag to the SAME physical admission used by
        // that gate, so AdvanceAttackDeparture can choose the next valid
        // station instead of waiting forever at an unattackable ribbon.
        *flags|=1u;
    }
    if(!found && chopperUsesFlightSupport28(chopper) && chopper->phase!=3) {
        const float dx=point[0]-chopper->position[0],dy=point[1]-chopper->position[1];
        AerialSourceProjection owner{};
        // Native probes and one movement step can cross open water while
        // following a valid authored air path. Admit only the aircraft's
        // immediate native planning neighborhood, not an infinite floor.
        if(std::hypot(dx,dy)<=chopperPlanningLookahead(chopper) &&
            (chopper->sourceAirTransit || aerialNavigationSourceOwnedSample(navigation,&chopper->sourceAir,point,&owner))) {
            if(height) {
                if(chopperUsesSourceTarget32(chopper))
                    *height=chopper->sourceClimbTarget!=std::numeric_limits<float>::lowest()?
                        chopper->sourceClimbTarget:chopper->position[2];
                else if(!chopper->sourceAirTransit)*height=owner.position[2]-3.0f;
                else if(chopper->phase==5 && chopper->current.pose)*height=chopper->current.pose->position[2]+5.5f;
                else *height=chopper->position[2];
            }
            if(flags)*flags=1u; // no ground attack/downwash owner here
            return 1;
        }
    }
    if(!found || !height || chopper->phase==3 || navigation->count || !navigation->sourceGround ||
        !navigation->sourceSectionCount)return found;
    if(chopperUsesSourceTarget32(chopper)) {
        float required;if(chopperSourceTargetHeight32(chopper,point,required))*height=required;
        return found;
    }
    // Explicit imported flight-height binding. The PC aircraft samples its
    // group1 path XYZ, subtracts3m, then keeps ground+5.5m as a minimum.
    // Replay24 uses this aircraft's retained linked PHG references. The old
    // height-only policy remains isolated below for legacy replay.
    // Phase3 has not placed this aircraft yet, so it keeps physical support
    // instead of assigning a path owner from the origin/previous hidden pose.
    // Ground/roof admission and all original PS2 flight/attack code remain
    // with their existing owners.
    AerialSourceProjection owner{};
    if(chopperUsesSourceAir(chopper)) {
        // The released attack controller must descend to its work sheet:
        // AttackGoal admits a drop only within10m of physical ground. The
        // separate PC cruise path cannot replace that phase-owned height.
        if(chopper->phase==4 || chopper->phase==5 || chopper->phase==6 || chopper->sourceAirTransit)return found;
        if(!aerialNavigationSourceOwnedSample(navigation,&chopper->sourceAir,point,&owner))return found;
        *height=std::max(*height,owner.position[2]-3.0f);return found;
    }
    // Replay<=23 retains the R5 height-only policy and its old acquisition.
    if(!aerialNavigationSourceProject(navigation,chopper->position,&owner))return found;
    const auto& section=navigation->sourceSections[owner.section];
    const auto& first=navigation->sourceNodes[section.firstNode+owner.segment];
    const auto& second=navigation->sourceNodes[section.firstNode+owner.segment+1];
    const float dx=second.position[0]-first.position[0],dy=second.position[1]-first.position[1];
    const float squared=dx*dx+dy*dy;
    float fraction=owner.fraction;
    if(squared>0.0f)fraction=std::clamp(((point[0]-first.position[0])*dx+
        (point[1]-first.position[1])*dy)/squared,0.0f,1.0f);
    const float authored=first.position[2]+(second.position[2]-first.position[2])*fraction-3.0f;
    *height=std::max(*height,authored);return found;
}

static bool chopperSourceBombFallHeight50(Chopper* chopper,float& height)
{
    hp2::ScopedTerrainSurface borrowed(&chopper->terrain);
    auto* surface=borrowed.Get();surface->lastGround=chopper->terrain.lastGround;
    const float point[4]{chopper->position[0],chopper->position[1],chopper->position[2],0};bool found=false;
    const float ground=chopperSourceElevation42(chopper,surface,point,nullptr,&found,false);
    if(found)height=ground-point[2];
    else {
        // Attack44 already admits a finite physical fallback when the SIM
        // query has no floor. Its no-hit return is the body's own Z, not
        // ground: using it produces zero fall time and FLT_MAX dispersion.
        AerialSupportSweep support{};
        if(!aerialNavigationSourceContactBelow(chopper->environment.navigation,point,&support))return false;
        height=-support.distance;
    }
    return std::isfinite(height) && height<0.0f;
}

static void chopperBombLaunchAtHeight50(const Chopper* chopper,float output[4],float spread,float height);

static bool chopperSourceAttackAdmitted37(Chopper* chopper)
{
    if(!chopperUsesSourceFlight37(chopper))return true;
    const auto* navigation=chopper->environment.navigation;
    if(!chopper->target || !chopper->target->movement || !chopper->target->movement->bindings.state ||
        !aerialNavigationSourceCursorValid(navigation,&chopper->sourceAir))return false;
    AerialSourceProjection target{};
    if(!aerialNavigationSourceProject(navigation,chopper->target->movement->bindings.state->position,&target) ||
        navigation->sourceComponents[chopper->sourceAir.currentSection]!=navigation->sourceComponents[target.section])return false;
    if(chopperUsesSourceAttack44(chopper)) {
        // AIChaseDefs.ini helicopterProjectileDropHeight=25.0; PC compares
        // actual helicopter/target body heights, not distance to the floor.
        // Keep PAL weapons, profiles and timers. PHG cruise remains unchanged.
        const float gap=chopper->position[2]-chopper->target->car->position[2];
        if(!(gap>=0.0f && gap<=25.0f) ||
            !aerialNavigationSourceRoadQuery(navigation,chopper->position,nullptr))return false;
        if(chopper->environment.route->nativePreparedInputVersion>=50u &&
            chopper->attackProfile>=0 && static_cast<size_t>(chopper->attackProfile)<chopper->environment.profileCount &&
            chopper->environment.profiles[chopper->attackProfile].munitionKind!=CHOPPER_MUNITION_ROCKET) {
            float height;
            if(!chopperSourceBombFallHeight50(chopper,height))return false;
        }
        hp2::ScopedTerrainSurface borrowed(&chopper->terrain);
        auto* surface=borrowed.Get();surface->lastGround=chopper->terrain.lastGround;
        const float point[4]{chopper->position[0],chopper->position[1],chopper->position[2],0};bool found=false;
        chopperSourceElevation42(chopper,surface,point,nullptr,&found,false);
        if(found && surface->lastGround) {
            const auto index=surface->lastGround->encoded-surface->topology->polygons;
            hp2::Require(index>=0 && static_cast<size_t>(index)<surface->topology->importedGroundCount,
                "PC attack contact has no source SIM owner");
            // Original body.contact+76 is SIM polygon byte59>>4. Its literal
            // value4 blocks release; do not infer a new material classification.
            if((surface->topology->importedGround[index].flags>>4)==4u)return false;
        }
        if(found)return true;
        AerialSupportSweep support{};
        return aerialNavigationSourceContactBelow(navigation,chopper->position,&support)!=0;
    }
    float roadHeight,minimum;
    if(!aerialNavigationSourceRoadQuery(navigation,chopper->position,&roadHeight) ||
        !chopperSourceContactMinimum33(chopper,chopper->position,minimum))return false;
    // PAL's ten-metre attack gate must refer to both the selected road and
    // its finite physical floor. A PHG projection/roof/void is not that zone.
    const float roadGap=chopper->position[2]-roadHeight;
    const float physicalGap=chopper->position[2]-(minimum-5.5f);
    if(roadGap<0 || roadGap>10.0f || physicalGap<0 || physicalGap>10.0f)return false;
    const float above[3]{chopper->position[0],chopper->position[1],chopper->position[2]+150.0f};
    return chopperSourceSegmentClear(chopper,chopper->position,above)!=0;
}

// Native35 passes source path data to PAL guidance. No PC turn-speed cap,
// cross-track force, profile hold or second collision controller is added.
static int32_t chopperBindNativeSourceGoal35(Chopper* chopper,float goal[3],float actualDestination[2])
{
    if(chopper->phase==3 || chopper->phase==5 || chopper->phase==6)return 0;
    const auto* target=chopper->target->movement->bindings.state;
    float destination[3]{goal[0],goal[1],target->position[2]};
    if(chopper->phase==0) {
        destination[0]=target->position[0]+.3f*target->velocity[0];
        destination[1]=target->position[1]+.3f*target->velocity[1];
    } else if(chopper->departure.pose)std::copy_n(chopper->departure.pose->position,3,destination);
    if(actualDestination)std::copy_n(destination,2,actualDestination);
    if(!chopperUpdateSourceAir(chopper)) {
        chopperFailure(chopper,"native35.path.owner",WORLD_SERVICES_INVALID_BINDING);return 1;
    }
    auto cursor=chopper->sourceAir;AerialSourceProjection waypoint{},endpoint{};
    const bool nativePath=chopperUsesNativeSourcePaths36(chopper);
    // PAL asks for a bounded path lookahead. The PC vehicle sampler can
    // continue past its destination; it belongs to the earlier binding.
    auto status=nativePath ?
        aerialNavigationSourcePlanPursuit(chopper->environment.navigation,&cursor,
            destination,chopperPlanningLookahead(chopper),&waypoint) :
        aerialNavigationSourcePlanPursuitAtPosition(chopper->environment.navigation,&cursor,
            chopper->position,destination,chopperPlanningLookahead(chopper),&waypoint);
    if(status==AERIAL_SOURCE_PLAN_UNREACHABLE &&
        chopper->environment.route->nativePreparedInputVersion>=49u) {
        // A PAL prediction or a future native workstation can cross a
        // disconnected PHG boundary before the followed car does. Preserve
        // its reachable source route before dispatching the native Exit.
        // Restart the same planner from the live cursor: its failed query
        // must not publish a speculative branch or another component.
        cursor=chopper->sourceAir;
        std::copy_n(target->position,3,destination);
        status=nativePath ?
            aerialNavigationSourcePlanPursuit(chopper->environment.navigation,&cursor,
                destination,chopperPlanningLookahead(chopper),&waypoint) :
            aerialNavigationSourcePlanPursuitAtPosition(chopper->environment.navigation,&cursor,
                chopper->position,destination,chopperPlanningLookahead(chopper),&waypoint);
        if(actualDestination)std::copy_n(destination,2,actualDestination);
    }
    if(status==AERIAL_SOURCE_PLAN_INVALID) {
        chopperFailure(chopper,"native35.path.links",WORLD_SERVICES_INVALID_BINDING);return 1;
    }
    if(status==AERIAL_SOURCE_PLAN_UNREACHABLE) {
        // Disconnected authored paths retain the native leave/re-enter
        // lifecycle, without invented links or a visible position jump.
        if(!chopperShiftTarget(chopper,nullptr)) {
            chopperFailure(chopper,"native35.path.leave",WORLD_SERVICES_OWNER_FAILURE);return 1;
        }
        return chopperLeaveCorridor(chopper,goal);
    }
    chopper->sourceAir=cursor;
    const bool atEnd=aerialNavigationSourceProject(chopper->environment.navigation,destination,&endpoint) &&
        waypoint.section==endpoint.section && waypoint.arcDistance==endpoint.arcDistance;
    const bool finalApproach=atEnd && std::hypot(waypoint.position[0]-chopper->position[0],
        waypoint.position[1]-chopper->position[1])<chopperPlanningLookahead(chopper);
    // A terminal projection is not the actual native reposition/attack
    // station. Its final leg uses PAL's destination and braking operand.
    chopper->sourceAirTransit=finalApproach && (!nativePath || chopper->phase==4)?2:0;
    if(!chopperUsesSourceHeight38(chopper))chopper->sourceClimbTarget=waypoint.position[2]-3.0f;
    if(nativePath) {
        // Keep XY on the actual linked PC path. A ground-road station may
        // be tens of metres away from its air-path projection; substituting
        // that station here creates an unauthored leg across the scenery.
        goal[0]=waypoint.position[0];goal[1]=waypoint.position[1];
        if(atEnd)goal[2]=-1.0f;else chopperSetGoalSpeed(chopper,goal);
        if(actualDestination && atEnd)std::copy_n(endpoint.position,2,actualDestination);
    } else if(finalApproach) {
        goal[0]=destination[0];goal[1]=destination[1];goal[2]=-1.0f;
    } else {
        goal[0]=waypoint.position[0];goal[1]=waypoint.position[1];
        chopperSetGoalSpeed(chopper,goal);
    }
    if(chopperUsesSourceControls40(chopper)) {
        // PAL chooses the requested speed and positional braking equilibrium
        // (ChooseAcceleration: x-speed*.1). Move consumes one source XYZ
        // sample for steering/height; its lookahead is NOT a speed request.
        float relative[2]{goal[0]-chopper->position[0],goal[1]-chopper->position[1]};
        chopperToLocal(chopper,relative,relative);
        // The PC turn controller must retain the positive speed request
        // around a bend/turnaround. PAL's front-half-plane gate belonged
        // with its turn-in-place actuator, which this source branch replaces.
        const bool sourceTurn=chopper->environment.route->nativePreparedInputVersion>=42u;
        chopper->sourceDesiredSpeed40=std::clamp(goal[2]>0.0f && (sourceTurn || relative[0]>0.0f) ?
            goal[2] : std::max(0.0f,relative[0]*10.0f),0.0f,chopperSourceSpeedLimit40);
    }
    return 0;
}

static int32_t chopperSourcePlanTarget33(Chopper* chopper,float goal[3],int32_t previousPhase,
    float actualDestination[2])
{
    if(chopper->phase==3 || chopper->phase==5 || chopper->phase==6)return 0;
    const auto* target=chopper->target->movement->bindings.state;
    bool work=chopper->phase==4 && chopper->departure.pose;
    float destination[3]{goal[0],goal[1],target->position[2]};
    if(chopper->phase==0) {
        destination[0]=target->position[0]+.3f*target->velocity[0];
        destination[1]=target->position[1]+.3f*target->velocity[1];
    } else if(chopper->departure.pose)std::copy_n(chopper->departure.pose->position,3,destination);
    // Arrival belongs to the real followed car or the native station, not
    // the source PHG's intermediate lookahead. This stack-only observation
    // is consumed by native35 guidance; it introduces no replay state.
    if(actualDestination)std::copy_n(chopper->phase==0?target->position:destination,2,actualDestination);
    if(!chopperUpdateSourceAir(chopper)) {
        chopperFailure(chopper,"plan33.cursor",WORLD_SERVICES_INVALID_BINDING);return 1;
    }
    auto cursor=chopper->sourceAir;AerialSourceProjection airGoal{};
    const float lookahead=std::max(std::abs(chopper->horizontalSpeed),8.9406f);
    auto status=aerialNavigationSourcePlanPursuitAtPosition(chopper->environment.navigation,&cursor,
        chopper->position,destination,lookahead,&airGoal);
    if(status==AERIAL_SOURCE_PLAN_UNREACHABLE && chopperUsesSourceTarget34(chopper)) {
        // A native lead/work station (or its prediction) can already be in
        // another literal PHG component while the actual followed car is
        // still reachable. PC select_helicopter_destination owns that actual
        // car position; it never substitutes a ground road between PHGs.
        cursor=chopper->sourceAir;
        status=aerialNavigationSourcePlanPursuitAtPosition(chopper->environment.navigation,&cursor,
            chopper->position,target->position,lookahead,&airGoal);
        if(status==AERIAL_SOURCE_PLAN_PLANNED) {
            work=false;
            if(actualDestination)std::copy_n(target->position,2,actualDestination);
        }
        else if(status==AERIAL_SOURCE_PLAN_UNREACHABLE) {
            // One PS2 actor replaces the PC family's disconnected routes.
            // Retire through its ORIGINAL visible Exit/Hide, retaining the
            // pursuit reservation. Its existing6s-minimum manager callback
            // re-enters from the new target sheet and acquires that PHG;
            // no links, ground-flight fallback or visible pose snap exist.
            chopper->sourceAirTransit=0;
            if(!chopperShiftTarget(chopper,nullptr)) {
                chopperFailure(chopper,"plan34.leave",WORLD_SERVICES_OWNER_FAILURE);return 1;
            }
            if(chopperLeaveCorridor(chopper,goal))return 1;
            chopperKeepGoalClearance(chopper,goal);return 0;
        }
    }
    if(status==AERIAL_SOURCE_PLAN_INVALID) {
        chopperFailure(chopper,"plan33.route",WORLD_SERVICES_INVALID_BINDING);return 1;
    }
    if(status==AERIAL_SOURCE_PLAN_UNREACHABLE) {
        chopper->sourceAirTransit=1;float minimum;
        chopper->sourceClimbTarget=chopperSourceContactMinimum33(chopper,chopper->position,minimum)?minimum:chopper->position[2];
        return 0;
    }
    // PC steer_helicopter_pursuit_retained keeps the actual moving direction
    // above13.4109m/s while braking before reversal. A graph solve alone
    // must not instantly reverse its live path under a fast aircraft.
    const auto& section=chopper->environment.navigation->sourceSections[chopper->sourceAir.currentSection];
    const auto& a=chopper->environment.navigation->sourceNodes[section.firstNode+chopper->sourceAir.currentSegment];
    const auto& b=chopper->environment.navigation->sourceNodes[section.firstNode+chopper->sourceAir.currentSegment+1];
    const float dx=b.position[0]-a.position[0],dy=b.position[1]-a.position[1],span=std::hypot(dx,dy);
    const float unit[2]{1,0};float forward[2];chopperRotate2(forward,unit,chopper->yaw);
    const float projected=span>0?chopper->horizontalSpeed*(forward[0]*dx+forward[1]*dy)/span:0;
    const int movingDirection=projected<0?-1:1;
    if(cursor.currentDirection!=movingDirection && std::abs(projected)>13.4109f) {
        goal[0]=chopper->position[0];goal[1]=chopper->position[1];goal[2]=-1.0f;
        AerialSourceProjection current{};
        if(aerialNavigationSourceOwnedSample(chopper->environment.navigation,&chopper->sourceAir,chopper->position,&current))
            chopper->sourceClimbTarget=current.position[2]-3.0f;
        return 0;
    }
    chopper->sourceAir=cursor;chopper->sourceClimbTarget=airGoal.position[2]-3.0f;
    float currentMinimum,endMinimum;bool lowClear=false;
    const bool exactWork34=chopperUsesSourceTarget34(chopper);
    const float* workEndpoint=exactWork34?destination:airGoal.position;
    if(work && chopperSourceContactMinimum33(chopper,chopper->position,currentMinimum) &&
        chopperSourceContactMinimum33(chopper,workEndpoint,endMinimum)) {
        const float lowFrom[3]{chopper->position[0],chopper->position[1],currentMinimum};
        const float lowTo[3]{workEndpoint[0],workEndpoint[1],endMinimum};
        float airTo[3]{airGoal.position[0],airGoal.position[1],std::max(endMinimum,chopper->sourceClimbTarget)};
        bool returnOwner=true;
        if(exactWork34) {
            // Admission and actuation must name the SAME native station.
            // Its return is the actual source PHG projection at that station,
            // not an unrelated moving lookahead endpoint along the road.
            AerialSourceProjection workReturn{};
            returnOwner=aerialNavigationSourceProject(chopper->environment.navigation,destination,&workReturn)!=0;
            if(returnOwner) {
                airTo[0]=workReturn.position[0];airTo[1]=workReturn.position[1];
                airTo[2]=std::max(endMinimum,workReturn.position[2]-3.0f);
            }
        }
        lowClear=returnOwner && chopperSourceSegmentClear(chopper,lowFrom,lowTo) &&
            chopperSourceSegmentClear(chopper,lowTo,airTo);
        if(lowClear && chopperUsesSourceTarget34(chopper)) {
            AerialSourceProjection owned{};
            lowClear=aerialNavigationSourceOwnedSample(chopper->environment.navigation,&chopper->sourceAir,chopper->position,&owned)!=0;
            if(lowClear) {
                const float airFrom[3]{owned.position[0],owned.position[1],std::max(currentMinimum,owned.position[2]-3.0f)};
                lowClear=chopperSourceSegmentClear(chopper,chopper->position,lowFrom) &&
                    chopperSourceSegmentClear(chopper,lowFrom,airFrom) &&
                    chopperSourceSegmentClear(chopper,lowTo,airFrom);
            }
            // Endpoint-only admission lets a low leg pass BELOW a roof in
            // its middle, then leaves no physical return to the source air
            // path. Require an open vertical return corridor along that
            // whole leg. The finite sweep is only an admission predicate;
            // its maximum never replaces any source/native target height.
            if(lowClear) {
                const float* lower=lowFrom[2]<=lowTo[2]?lowFrom:lowTo;
                const float* upper=lower==lowFrom?lowTo:lowFrom;
                const float length=std::hypot(upper[0]-lower[0],upper[1]-lower[1]);
                const float slope=length>0?(upper[2]-lower[2])/length:0.0f;AerialSupportSweep corridor{};
                if(aerialNavigationSourceSweep(chopper->environment.navigation,lower,upper,slope,&corridor))
                    lowClear=corridor.requiredHeight<=lower[2];
            }
        }
    }
    const bool workReached=work && std::hypot(chopper->position[0]-destination[0],chopper->position[1]-destination[1])<30.0f;
    const bool retainedWork=work && previousPhase==4 && chopper->sourceAirTransit==2;
    chopper->sourceAirTransit=work && lowClear && (retainedWork || workReached)?2:0;
    // Source30's admitted direct-work owner uses the native station and
    // the original positional/braking sentinel, including retained work as
    // AttackGoal advances that SAME station. Returning an old road goal and
    // target speed here invalidates the just-proved admission geometry.
    if(exactWork34 && chopper->sourceAirTransit==2) {
        goal[0]=destination[0];goal[1]=destination[1];goal[2]=-1.0f;return 0;
    }
    // Legacy33 retains its previous PHG/native handoff operands.
    if(workReached && lowClear)return 0;
    goal[0]=airGoal.position[0];goal[1]=airGoal.position[1];return 0;
}

static int32_t chopperSourcePlanTarget32(Chopper* chopper,float goal[3],int32_t previousPhase,
    float actualDestination[2])
{
    if(chopperUsesSourceTarget33(chopper))return chopperSourcePlanTarget33(chopper,goal,previousPhase,actualDestination);
    // Native PlanGoal/AttackGoal already chose the phase, work station and
    // SPEED operand. The imported adapter supplies only its source transit
    // target XYZ. It does not make a second attack/height admission choice.
    if(chopper->phase==3 || chopper->phase==5 || chopper->phase==6)return 0;
    const bool work=chopper->phase==4 && chopper->departure.pose;
    const bool committedWork=work && previousPhase==4 && chopper->sourceAirTransit==2;
    const auto nativeHeight=[&] {
        float physical;
        // Free air is not a fabricated road floor. Retaining actual height
        // until finite support is present leaves native no-attack flags and
        // the real ground/drop query in charge of attack admission.
        chopper->sourceClimbTarget=aerialNavigationSourcePhysicalQuery(chopper->environment.navigation,
            chopper->position,&physical,nullptr)?physical:chopper->position[2];
    };
    if(committedWork) {nativeHeight();return 0;}
    const auto* target=chopper->target->movement->bindings.state;
    float destination[3]{goal[0],goal[1],target->position[2]};
    if(chopper->phase==0) {
        destination[0]=target->position[0]+.3f*target->velocity[0];
        destination[1]=target->position[1]+.3f*target->velocity[1];
    } else if(chopper->departure.pose)std::copy_n(chopper->departure.pose->position,3,destination);
    if(!chopperUpdateSourceAir(chopper)) {
        chopperFailure(chopper,"plan32.cursor",WORLD_SERVICES_INVALID_BINDING);return 1;
    }
    auto cursor=chopper->sourceAir;
    if(chopper->sourceAirTransit) {
        const float unit[2]{1,0};float forward[2];chopperRotate2(forward,unit,chopper->yaw);
        if(!aerialNavigationSourceAcquire(chopper->environment.navigation,chopper->position,forward,&cursor)) {
            chopperFailure(chopper,"plan32.acquire",WORLD_SERVICES_INVALID_BINDING);return 1;
        }
    }
    // PC police_support_x87::helicopter_path_target samples full XYZ at
    // max(abs(actual speed),8.9406m), then subtracts3m from world height.
    // The native controller's own lookahead/speed response is not retuned.
    const float lookahead=std::max(std::abs(chopper->horizontalSpeed),8.9406f);
    AerialSourceProjection airGoal{};
    const auto status=aerialNavigationSourcePlanPursuit(chopper->environment.navigation,&cursor,destination,lookahead,&airGoal);
    if(status==AERIAL_SOURCE_PLAN_INVALID) {
        chopperFailure(chopper,"plan32.route",WORLD_SERVICES_INVALID_BINDING);return 1;
    }
    if(status==AERIAL_SOURCE_PLAN_UNREACHABLE) {
        // Literal source PHG can contain separate components. Preserve the
        // native ground guidance between them; never orbit a stale endpoint.
        chopper->sourceAirTransit=1;nativeHeight();return 0;
    }
    chopper->sourceAir=cursor;
    AerialSourceProjection destinationOwner{};
    const bool atEnd=aerialNavigationSourceProject(chopper->environment.navigation,destination,&destinationOwner) &&
        airGoal.section==destinationOwner.section && airGoal.arcDistance==destinationOwner.arcDistance;
    const float dx=airGoal.position[0]-chopper->position[0],dy=airGoal.position[1]-chopper->position[1];
    if(work && atEnd && std::hypot(dx,dy)<30.0f) {
        // Original native30m work approach: hand off ONCE after the source
        // route destination is actually reached. The existing transit byte
        // retains that owner for this native attack phase. AttackGoal moves
        // its drop station along the road during ONE attack; those advances
        // must not restart high PHG transit on every10Hz work update.
        chopper->sourceAirTransit=2;nativeHeight();return 0;
    }
    chopper->sourceAirTransit=0;
    chopper->sourceClimbTarget=airGoal.position[2]-3.0f;
    if(atEnd && chopper->phase==0 && std::hypot(dx,dy)<30.0f)return 0;
    goal[0]=airGoal.position[0];goal[1]=airGoal.position[1];
    return 0;
}

// ClearVariables PAL1E7C38..1E7D04 intentionally preserves the phase and
// embedded terrain owner. Its route coordinate is refreshed at the origin.
void chopperClearVariables(Chopper* chopper)
{
    hp2::Require(chopper && chopper->environment.route,"Chopper clear has no loaded route");
    chopper->planningCooldown=0.0f;chopper->target=nullptr;chopper->movementMode=0;
    chopper->current={};chopper->departure={};chopper->previousTarget={};
    std::fill_n(chopper->position,3,0.0f);rotationMatrixIdentity(chopper->frame);
    trackRouteUpdateLocation(chopper->environment.route,&chopper->routeLocation,chopper->position);
    chopper->attackSeconds=25.0f;chopper->forceFirstPlayerTarget=0;
    chopper->horizontalSpeed=0.0f;chopper->forwardAcceleration=0.0f;chopper->yawRate=0.0f;
    chopper->roll=0.0f;chopper->desiredRoll=0.0f;chopper->yaw=0.0f;chopper->pitch=0.0f;
    chopper->desiredPitch=0.0f;chopper->turnRate=0.0f;chopper->verticalVelocity=0.0f;
    chopper->groundHeight=0.0f;chopper->downwashEnabled=0;chopper->targetDistance=0.0f;
    chopper->attackProfile=0;chopper->drops=0;chopper->launchPattern=0;
    chopper->dropDelay=0.0f;chopper->totalDrops=0;chopper->blockedSeconds=0.0f;
    aerialNavigationSourceCursorReset(&chopper->sourceAir);
    chopper->sourceAirTransit=0;
    chopper->sourceClimbTarget=std::numeric_limits<float>::lowest();
    chopper->sourceDesiredSpeed40=chopper->sourceThrottle40=0.0f;
}

// Final PAL1E7D08..1E7F80. Native targets and route references are converted
// through their original stable indices; no host pointer bytes enter replay.
void chopperDoSnapshot(Chopper* chopper,ReplaySnapshot* snapshot)
{
    hp2::Require(chopper && snapshot && chopper->environment.world &&
        chopper->environment.road && chopper->environment.route,
        "Chopper snapshot has no actual World/route owners");
    replaySnapshotBeginSection(snapshot,chopper,"Chopper");
    if(snapshot->restoring) {
        chopperHide(chopper);
        hp2::Require(chopper->result==WORLD_SERVICES_OK,"Chopper snapshot could not retire its real sound/terrain state");
    }
    replaySnapshotMoveData(snapshot,&chopper->phase,1,-1,0);
    if(chopper->phase!=6) {
        replaySnapshotMoveFloat(snapshot,&chopper->planningCooldown);
        Car* target=chopper->target?chopper->target->car:nullptr;
        worldSnapshotCarPointer(chopper->environment.world,snapshot,&target);
        if(snapshot->restoring) {
            chopper->target=nullptr;
            for(std::size_t index=0;index<chopper->environment.targetCount;++index)
                if(chopper->environment.targets[index].car==target && target) {
                    chopper->target=&chopper->environment.targets[index];break;
                }
            hp2::Require(!target || chopper->target,"Chopper snapshot target is absent from its real World target views");
        }
        replaySnapshotMoveData(snapshot,&chopper->movementMode,1,-1,0);
        carRecoverySnapshotGroup(chopper->environment.road,snapshot,&chopper->current.group);
        carRecoverySnapshotPoseInGroup(chopper->current.group,snapshot,&chopper->current.pose);
        carRecoverySnapshotGroup(chopper->environment.road,snapshot,&chopper->departure.group);
        carRecoverySnapshotPoseInGroup(chopper->departure.group,snapshot,&chopper->departure.pose);
        carRecoverySnapshotGroup(chopper->environment.road,snapshot,&chopper->previousTarget.group);
        carRecoverySnapshotPoseInGroup(chopper->previousTarget.group,snapshot,&chopper->previousTarget.pose);
        trackRouteLocationSnapshot(chopper->environment.route,&chopper->routeLocation,snapshot);
        replaySnapshotMoveData(snapshot,chopper->position,12,-1,0);
        replaySnapshotMoveMatrix(snapshot,chopper->frame,64);
        replaySnapshotMoveFloat(snapshot,&chopper->horizontalSpeed);
        float acceleration[2]={chopper->forwardAcceleration,chopper->yawRate};
        replaySnapshotMoveData(snapshot,acceleration,8,-1,0);
        if(snapshot->restoring) {chopper->forwardAcceleration=acceleration[0];chopper->yawRate=acceleration[1];}
        replaySnapshotMoveFloat(snapshot,&chopper->roll);
        replaySnapshotMoveFloat(snapshot,&chopper->desiredRoll);
        replaySnapshotMoveFloat(snapshot,&chopper->yaw);
        replaySnapshotMoveFloat(snapshot,&chopper->pitch);
        replaySnapshotMoveFloat(snapshot,&chopper->desiredPitch);
        replaySnapshotMoveFloat(snapshot,&chopper->turnRate);
        replaySnapshotMoveFloat(snapshot,&chopper->verticalVelocity);
        replaySnapshotMoveFloat(snapshot,&chopper->groundHeight);
        replaySnapshotMoveData(snapshot,&chopper->downwashEnabled,1,4,0);
        replaySnapshotMoveFloat(snapshot,&chopper->targetDistance);
        replaySnapshotMoveData(snapshot,&chopper->attackProfile,1,-1,0);
        replaySnapshotMoveInteger(snapshot,&chopper->drops,4);
        replaySnapshotMoveFloat(snapshot,&chopper->dropDelay);
        replaySnapshotMoveInteger(snapshot,&chopper->launchPattern,4);
        replaySnapshotMoveFloat(snapshot,&chopper->attackSeconds);
        replaySnapshotMoveFloat(snapshot,&chopper->blockedSeconds);
        replaySnapshotMoveInteger(snapshot,&chopper->totalDrops,4);
    } else if(snapshot->recording || snapshot->restoring) {
        // The released body adds this mode gate: checksum-only traversal
        // must not clear the parked Chopper's live variables.
        chopperClearVariables(chopper);
    }
    if(snapshot->wireFormat==REPLAY_SNAPSHOT_NATIVE && snapshot->nativeStateVersion>=24u &&
        chopperUsesSourceAir(chopper)) {
        replaySnapshotMoveData(snapshot,&chopper->sourceAir,32,-1,0);
        const bool parked=chopper->phase==3 || chopper->phase==6;
        AerialSourceCursor empty{};aerialNavigationSourceCursorReset(&empty);
        if(!aerialNavigationSourceCursorValid(chopper->environment.navigation,&chopper->sourceAir) &&
            !(parked && memcmp(&empty,&chopper->sourceAir,sizeof(empty))==0))
            snapshot->result=REPLAY_SNAPSHOT_UNRESOLVED_REFERENCE;
        if(snapshot->nativeStateVersion>=28u) {
            replaySnapshotMoveData(snapshot,&chopper->sourceAirTransit,1,-1,0);
            replaySnapshotMoveData(snapshot,&chopper->sourceClimbTarget,4,-1,0);
            const int32_t maximumTransit=snapshot->nativeStateVersion>=29u?2:1;
            if(chopper->sourceAirTransit<0 || chopper->sourceAirTransit>maximumTransit)
                snapshot->result=REPLAY_SNAPSHOT_UNRESOLVED_REFERENCE;
            if(!std::isfinite(chopper->sourceClimbTarget))snapshot->result=REPLAY_SNAPSHOT_UNRESOLVED_REFERENCE;
        } else if(snapshot->restoring) {
            chopper->sourceAirTransit=0;chopper->sourceClimbTarget=std::numeric_limits<float>::lowest();
        }
    } else if(snapshot->restoring) aerialNavigationSourceCursorReset(&chopper->sourceAir);
    if(snapshot->wireFormat==REPLAY_SNAPSHOT_NATIVE && snapshot->nativeStateVersion>=35u &&
        chopperUsesSourceAir(chopper)) {
        // Like DynamicCollisionBody, retire native interest/cache pointers
        // in both real capture and restore, preserving only the logical
        // source selection. No topology/cache/borrowed pointer is serialized.
        auto& surface=chopper->terrain;
        auto layer=surface.importedGroundLayer;
        auto ordinal=surface.importedBoundaryOrdinal;
        auto forward=surface.importedBoundaryForward;
        uint32_t groundIndex=UINT32_MAX;
        if(snapshot->nativeStateVersion>=39u && surface.lastGround && surface.lastGround->encoded)
            groundIndex=static_cast<uint32_t>(surface.lastGround->encoded-surface.topology->polygons);
        if(snapshot->recording || snapshot->restoring)terrainSurfaceReset(&surface);
        replaySnapshotMoveUnsigned(snapshot,&layer,1);
        replaySnapshotMoveInteger(snapshot,&ordinal,2);
        replaySnapshotMoveUnsigned(snapshot,&forward,1);
        if(snapshot->nativeStateVersion>=39u)replaySnapshotMoveUnsigned(snapshot,&groundIndex,4);
        if(layer>15u || ordinal< -1 || (ordinal>=0 && (!surface.topology ||
            static_cast<size_t>(ordinal)>=surface.topology->importedBoundaryOrderCount)) || forward>1u)
            snapshot->result=REPLAY_SNAPSHOT_NONCANONICAL_EXTENSION;
        if(snapshot->result==REPLAY_SNAPSHOT_OK) {
            surface.importedGroundLayer=layer;surface.importedBoundaryOrdinal=ordinal;
            surface.importedBoundaryForward=forward;
            if(snapshot->nativeStateVersion>=39u && (snapshot->recording || snapshot->restoring) &&
                !terrainSurfaceImportedFlightBindGround(&surface,chopper->position,groundIndex))
                snapshot->result=REPLAY_SNAPSHOT_UNRESOLVED_REFERENCE;
        }
    }
    if(snapshot->wireFormat==REPLAY_SNAPSHOT_NATIVE && snapshot->nativeStateVersion>=40u) {
        replaySnapshotMoveFloat(snapshot,&chopper->sourceDesiredSpeed40);
        replaySnapshotMoveFloat(snapshot,&chopper->sourceThrottle40);
        if(!std::isfinite(chopper->sourceDesiredSpeed40) || !std::isfinite(chopper->sourceThrottle40) ||
            std::abs(chopper->sourceThrottle40)>1.0f)snapshot->result=REPLAY_SNAPSHOT_NONCANONICAL_EXTENSION;
    } else if(snapshot->restoring)chopper->sourceDesiredSpeed40=chopper->sourceThrottle40=0.0f;
    replaySnapshotEndSection(snapshot);
}

Chopper::Chopper(const hp2::ChopperConstructionBindings& bindings)
{
    hp2::Require(bindings.terrain && bindings.objects && bindings.effects && bindings.sound &&
        bindings.parameters && bindings.environment.world &&
        bindings.environment.route && bindings.environment.route->nodeCount>0 &&
        bindings.environment.road && bindings.environment.navigation &&
        bindings.environment.munitions && bindings.environment.particles,
        "Chopper construction has incomplete loaded World/resource owners");
    environment=bindings.environment;result=WORLD_SERVICES_OK;visible=0;position[3]=0.0f;
    sound=nullptr;commands=nullptr;downwash=nullptr;
    terrainSurfaceInitialize(&terrain,bindings.terrain);
    trackRouteLocationInitialize(&routeLocation);
    auto storage=std::make_unique<ChopperOwnedState>();storage->objects=bindings.objects;
    try {
        // Final PAL2B95B8; the beta supplies no resource bytes.
        storage->model=worldObjectCreate(bindings.objects,hashString("TRACK_HELICOPTER"),nullptr,1);
        hp2::Require(storage->model,"Chopper model TRACK_HELICOPTER is unavailable");
        WorldAudioResult audioResult;
        storage->sound.reset(carSoundCreateChopper(this,bindings.sound,&audioResult));
        hp2::Require(storage->sound && audioResult==WORLD_AUDIO_OK,"Chopper sound construction failed");
        sound=storage->sound.get();
        hp2::Require(chopperDownwashInitialize(&storage->downwash,bindings.effects)==WORLD_SERVICES_OK,
            "Chopper XEM_HELI_DUST emitter construction failed");
        downwash=&storage->downwash;commands=&storage->commands;
        chopperClearVariables(this);phase=6;
        if(!bindings.parameters->fastSpeedTrapSpawns && !bindings.parameters->demoReplay) {
            // PAL cell31D7F4 is gEasterEggs.records, not loaded TrackInfo.
            // Its+0x148 is record5.unlocked (5*0x38+0x30).
            const auto& eggs=hp2::frontend::easterEggs;
            hp2::Require(eggs.records && eggs.recordCount>5,"Chopper has no canonical EasterEggs table");
            if(eggs.records[5].unlocked)forceFirstPlayerTarget=1;
        }
        ownedState=storage.release();hp2::ChopperSynchronizeTargets(*this);
    } catch(...) {
        // Synchronization validates the published owner. Retire it too if
        // validation fails after release(), just as before publication.
        delete ownedState;ownedState=nullptr;
        sound=nullptr;commands=nullptr;downwash=nullptr;
        terrainSurfaceDispose(&terrain);throw;
    }
}

Chopper::~Chopper()
{
    if(!ownedState)return;
    delete ownedState;ownedState=nullptr;sound=nullptr;downwash=nullptr;commands=nullptr;
    terrainSurfaceDispose(&terrain);
}

namespace hp2 {
void ChopperSynchronizeTargets(Chopper& chopper)
{
    if(!chopper.ownedState)return;
    World& world=*chopper.environment.world;
    Require(world.totalCars>=0 && world.totalCars<=WORLD_MAX_CARS,"Chopper has an invalid World car table");
    Car* previous=chopper.target?chopper.target->car:nullptr;chopper.target=nullptr;
    auto& targets=chopper.ownedState->targets;
    for(size_t i=0;i<targets.size();++i) {
        Car* car=i<static_cast<size_t>(world.totalCars)?world.carTable[i]:nullptr;
        targets[i]={car,car?car->Movement():nullptr,car?car->Driver():nullptr};
        if(car && car==previous)chopper.target=&targets[i];
    }
    chopper.environment.targets=targets.data();chopper.environment.targetCount=static_cast<size_t>(world.totalCars);
}
}

void chopperApproach(float target,float* value,float maximumStep)
{
    const float difference=fabsf(target-*value);
    if (difference<maximumStep) maximumStep=difference;
    if (target<*value) maximumStep=-maximumStep;
    *value+=maximumStep;
}

void chopperRotateYaw(Chopper* chopper,float degrees)
{
    chopper->yaw-=degrees;
    if (chopper->yaw<0.0f) chopper->yaw+=360.0f;
    else if (chopper->yaw>360.0f) chopper->yaw-=360.0f;
}

float chopperMinimumAcceleration(const Chopper* chopper)
{
    return chopper->phase==1 || chopper->phase==2 ? -120.0f : -60.0f;
}

float chopperResponseScale(float value) { return value*100.0f; }

void chopperChooseYawRate(Chopper* chopper,const float desired[2],float error)
{
    chopper->yawRate=fabsf(error)>=90.0f ? 0.0f : chopperResponseScale(desired[1]);
    const float magnitude=fabsf(chopper->yawRate);chopper->desiredRoll=0.0f;
    if (magnitude>5.0f) {
        float roll=magnitude-5.0f;if (roll>20.0f) roll=20.0f;
        if (chopper->yawRate<0.0f) roll=-roll;
        chopper->desiredRoll=roll;
    }
}

void chopperChooseTurnRate(Chopper* chopper,float desired,float scale)
{
    const float limit=scale*90.0f;
    chopper->turnRate=desired< -limit ? -limit : (desired>limit ? limit : desired);
    chopper->desiredRoll=0.0f;
}

void chopperSetGoalSpeed(const Chopper* chopper, float goal[3])
{
    goal[2] = chopper->target->movement->bindings.state->speed + 30.0f;
}

void chopperSetCurrentGoal(const Chopper* chopper, float goal[3])
{
    goal[0] = chopper->current.pose->position[0];
    goal[1] = chopper->current.pose->position[1];
}

WorldServicesResult chopperDownwashInitialize(ChopperDownwash* downwash, ChopperMunitionEffects* effects)
{
    if (!downwash || !effects) return WORLD_SERVICES_INVALID_BINDING;
    memset(downwash, 0, sizeof(*downwash));
    downwash->effects = effects;
    return chopperEffectsCreatePersistentGroup(effects, hashString("XEM_HELI_DUST"),
        &downwash->first, &downwash->last);
}

void chopperDownwashDispose(ChopperDownwash* downwash)
{
    if (!downwash || !downwash->effects) return;
    chopperEffectsReleasePersistentGroup(downwash->effects, &downwash->first, &downwash->last);
}

void chopperUpdateDownwash(Chopper* chopper, float elapsed)
{
    const float height = chopper->position[2] - chopper->groundHeight;
    const float intensity = (11.0f - height) * 0.10000000149011612f;
    if (!(0.0f < intensity)) return;
    ChopperDownwash* downwash = chopper->downwash;
    if (!downwash || !downwash->effects) {
        chopper->result = WORLD_SERVICES_INVALID_BINDING;
        return;
    }
    float frame[16];
    rotationMatrixIdentity(frame);
    frame[12] = chopper->position[0];
    frame[13] = chopper->position[1];
    frame[14] = chopper->groundHeight;
    const float delta = (-minimumFinite(intensity, 1.0f)) * elapsed;
    for (ChopperEffectInstance* instance = downwash->first; instance; instance = instance->next) {
        const WorldServicesResult result = chopperEffectsEmit(downwash->effects, instance, frame, delta);
        if (result != WORLD_SERVICES_OK) { chopper->result = result; return; }
    }
}

static ChopperTarget* firstTarget(Chopper* chopper)
{
    const World* world = chopper->environment.world;
    if (!world || world->totalCars <= 0) {
        chopper->result = WORLD_SERVICES_INVALID_BINDING;
        return NULL;
    }
    for (size_t index = 0; index < chopper->environment.targetCount; ++index)
        if (chopper->environment.targets[index].car == world->carTable[0])
            return &chopper->environment.targets[index];
    chopper->result = WORLD_SERVICES_INVALID_BINDING;
    return NULL;
}

void chopperProcessCommands(Chopper* chopper)
{
    if (!chopper->commands) { chopper->result = WORLD_SERVICES_INVALID_BINDING; return; }
    if (chopper->forceFirstPlayerTarget) {
        ChopperTarget* first = firstTarget(chopper);
        if (!first) return;
        if (chopper->target != first) chopperShiftTarget(chopper, first);
    }
    if (chopper->commands->toggleTarget) {
        if (chopper->phase == 6) {
            ChopperTarget* first = firstTarget(chopper);
            if (!first) return;
            chopperShiftTarget(chopper, first);
        } else chopperShiftTarget(chopper, NULL);
        chopper->commands->toggleTarget = 0;
    }
    if (chopper->commands->dropSmokeAtFirstPlayer) {
        ChopperMunitionRegistry* registry = chopper->environment.munitions;
        if (!registry || !registry->bindings.players || registry->bindings.players->count <= 0) {
            chopper->result = WORLD_SERVICES_INVALID_BINDING;
            return;
        }
        const CarMovement* first = registry->bindings.players->players[0]->car;
        if (!first || !first->bindings.state || !first->bindings.owner) {
            chopper->result = WORLD_SERVICES_INVALID_BINDING;
            return;
        }
        float frame[16];
        memcpy(frame, first->bindings.state->orientation, sizeof(frame));
        memcpy(frame + 12, first->bindings.owner->position, 3 * sizeof(float));
        frame[14] = frame[14] + 15.0f;
        ChopperMunition* smoke = chopperSmokeBombCreate(registry);
        if (!smoke) { chopper->result = registry->result; return; }
        chopperMunitionSetTransform(smoke, frame, first->bindings.state->velocity);
        chopper->commands->dropSmokeAtFirstPlayer = 0;
    }
}

static int32_t chopperPlanGoalWithDestination35(Chopper* chopper,float goal[3],float actualDestination[2]);

void chopperUpdateGuidance(Chopper* chopper)
{
    float goal[3];
    chopper->movementMode = 0;
    if (chopperPlanGoalWithDestination35(chopper,goal,nullptr) ||
        chopper->result != WORLD_SERVICES_OK) return;
    if(chopperUsesSourceControls40(chopper) && chopper->phase!=3 && chopper->phase!=5 && chopper->phase!=6) {
        // Keep PAL's requested speed and positional braking equilibrium
        // (ChooseAcceleration: x-speed*.1). Only the flight actuator below
        // changes. No PAL turn-in-place/edge-probe controller is stacked on it.
        return;
    }
    // Keep the published34 replay adaptation isolated. Native35 hands PAL
    // an intermediate path point or its actual final destination above, so
    // its original turn-in-place and guidance branches run unchanged.
    bool intermediateAirGoal=false;
    if((chopperUsesSourceTarget34(chopper) || chopperUsesSourceFlight37(chopper)) &&
            (chopperUsesSourceFlight37(chopper) || !chopper->sourceAirTransit) &&
            (chopper->phase==0 || chopper->phase==4) && chopper->target &&
            chopper->target->movement && chopper->target->movement->bindings.state) {
        const float* target=chopper->target->movement->bindings.state->position;
        intermediateAirGoal=std::hypot(target[0]-chopper->position[0],target[1]-chopper->position[1])>=5.0f;
    }
    if (!intermediateAirGoal && chopperTryTurnInPlace(chopper, goal)) return;
    const float error = chopperWrapDegrees((float)vectorAtan2Angle(goal[0], goal[1]) * 0.0054931640625f);
    if (fabsf(chopper->horizontalSpeed) <= 0.0010000000474974513f && 20.0f < fabsf(error)) {
        chopper->movementMode = 1;
        chopperChooseTurnRate(chopper, error, 2.0f);
        return;
    }
    if(chopperUsesSourceTarget34(chopper) && !chopper->sourceAirTransit &&
            chopper->phase!=3 && chopper->phase!=5 && chopper->phase!=6 && goal[2]>0.0f) {
        // PC police_support_x87::limit_turn_speed applies to this PHG
        // target before speed controls. The native road controller's speed
        // alone does not describe an authored air-path turn. Keep its
        // acceleration/braking/yaw, but transfer the source speed ceiling.
        // ai_direction_x87 returns the wrapped target-heading difference
        // in turns; goal is already in the actual native local frame.
        const float sourceRadians=6.2831854820251465f;
        const float angle=std::abs(std::atan2(goal[1],goal[0])/sourceRadians);
        const double difference=1.0-std::cos(double(angle)*sourceRadians);
        if(double(0.01f)<difference) {
            const float limit=static_cast<float>((double(0.25f)*sourceRadians)*(double(5.0f)/difference));
            if(limit<goal[2])goal[2]=limit;
        }
    }
    chopperChooseYawRate(chopper, goal, error);
    chopperChooseAcceleration(chopper, goal);
    chopperAvoidCorridorEdges(chopper);
}

WorldServicesResult chopperAdvance(Chopper* chopper, float elapsed)
{
    if(!chopper)return WORLD_SERVICES_INVALID_BINDING;
    if (!chopper->environment.particles || !chopper->environment.munitions ||
        !chopper->environment.munitions->bindings.effects ||
        chopper->environment.munitions->bindings.effects->particles != chopper->environment.particles)
        return chopperFailure(chopper,"advance.bindings",WORLD_SERVICES_INVALID_BINDING);
    chopperProcessCommands(chopper);
    if (chopper->result != WORLD_SERVICES_OK) return chopperFailure(chopper,"commands",chopper->result);
    ChopperMunitionEffects* effects = chopper->environment.munitions->bindings.effects;
    chopperEffectsSweep(effects);
    if (effects->result != WORLD_SERVICES_OK) return chopperFailure(chopper,"effects.sweep",effects->result);
    if (chopper->phase == 6) return chopper->result;
    chopper->planningCooldown = chopper->planningCooldown - elapsed;
    if (chopper->planningCooldown < 0.0f) {
        chopper->planningCooldown = chopper->planningCooldown + 0.10000000149011612f;
        chopperUpdateGuidance(chopper);
        if (chopper->result != WORLD_SERVICES_OK) return chopperFailure(chopper,"guidance",chopper->result);
    }
    // LeaveCorridor can retire the actor DURING this guidance call. Its
    // Hide has already released the physical context; a hidden native35
    // aircraft must not enter Move and query that retired owner afterwards.
    if (chopper->phase == 3 || (chopperUsesSourceOwner35(chopper) && chopper->phase==6)) return chopper->result;
    const int32_t moved = chopperMove(chopper, elapsed);
    if (chopper->result != WORLD_SERVICES_OK) return chopperFailure(chopper,"move",chopper->result);
    /* DrawChopper's Render member publishes this live frame/visibility to
     * the model. The native renderer borrows Chopper.frame and modelKey;
     * it does not maintain another physical transform or gate emission. */
    chopper->visible = 1;
    if(chopper->ownedState) {
        auto* model=chopper->ownedState->model;
        std::copy_n(chopper->frame,16,model->frame);model->hasFrame=1;
    }
    if (chopper->downwashEnabled) chopperUpdateDownwash(chopper, elapsed);
    if (chopper->result != WORLD_SERVICES_OK) return chopperFailure(chopper,"downwash",chopper->result);
    if (moved) chopper->blockedSeconds = 0.0f;
    else {
        chopper->blockedSeconds = chopper->blockedSeconds + elapsed;
        if (0.5f <= chopper->blockedSeconds) {
            chopper->blockedSeconds = 0.0f;
            chopper->phase = 5;
        }
    }
    return chopper->result;
}

void chopperBuildFrame(Chopper* chopper)
{
    float yaw=180.0f-chopper->yaw;if (yaw<0.0f) yaw+=360.0f;
    rotationMatrixIdentity(chopper->frame);
    chopper->frame[0]=chopper->frame[5]=chopper->frame[10]=1.1f;
    motionMatrixRotateX(chopper->frame,chopper->frame,(uint16_t)(convertFloatToInt32(chopper->roll*65536.0f)/360));
    motionMatrixRotateY(chopper->frame,chopper->frame,(uint16_t)(convertFloatToInt32((360.0f-chopper->pitch)*65536.0f)/360));
    motionMatrixRotateYaw(chopper->frame,chopper->frame,(uint16_t)(convertFloatToInt32(yaw*65536.0f)/360));
    chopper->frame[12]=chopper->position[0];chopper->frame[13]=chopper->position[1];chopper->frame[14]=chopper->position[2]+2.3f;
}

static void chopperDropMunitionsAdmitted(Chopper* chopper);

void chopperAttackGoal(Chopper* chopper, float goal[3])
{
    const CarRecoveryPose* pose = carDriverCurrentPose(chopper->target->driver, 1);
    if (pose != chopper->previousTarget.pose) {
        const CarRecoveryGroup* group = carDriverCurrentGroup(chopper->target->driver, 1);
        const float x = pose->position[0] - chopper->previousTarget.pose->position[0];
        const float y = pose->position[1] - chopper->previousTarget.pose->position[1];
        const float xx = x * x, yy = y * y;
        float distance = sqrtf(xx + yy);
        if (group != chopper->previousTarget.group || chopper->previousTarget.pose < pose)
            distance = -distance;
        chopper->targetDistance += distance;
        chopper->previousTarget.group = group;
        chopper->previousTarget.pose = pose;
    }
    chopperRefreshAttackDeparture(chopper);
    if (chopper->result != WORLD_SERVICES_OK) return;
    if(chopperUsesSourceAttack44(chopper) && chopper->phase!=4)return;
    int32_t drop = 0;
    if (chopper->drops > 0) {
        chopper->dropDelay -= 0.1f;
        drop = chopper->dropDelay < 0.0f;
    } else {
        const float x = chopper->position[0] - chopper->departure.pose->position[0];
        const float y = chopper->position[1] - chopper->departure.pose->position[1];
        const float xx = x * x, yy = y * y;
        if (sqrtf(xx + yy) < 30.0f) {
            const CarRecoveryPose* current = chopper->current.pose;
            const float lateralX = (chopper->position[0] - current->position[0]) * current->direction[1];
            const float lateralY = (chopper->position[1] - current->position[1]) * current->direction[0];
            float lateral = lateralX - lateralY;
            if (0.0f < lateral) lateral -= current->halfWidths[1];
            else lateral = -(lateral + current->halfWidths[0]);
            drop = lateral < 0.0f;
        }
    }
    const bool sourceAttack44=chopperUsesSourceAttack44(chopper);
    const bool attackSurface=(sourceAttack44 || chopperSourceAttackAdmitted37(chopper)) &&
        (!chopperUsesFlightSupport28(chopper) ||
            aerialNavigationSourcePhysicalQuery(chopper->environment.navigation,chopper->position,nullptr,nullptr));
    if (drop && attackSurface && chopperNavigationQuery(chopper,chopper->position,NULL,NULL)) {
        chopperRefreshGround(chopper);
        if (sourceAttack44?chopperSourceAttackAdmitted37(chopper):chopper->position[2]-chopper->groundHeight<=10.0f) {
            if(sourceAttack44)chopperDropMunitionsAdmitted(chopper);
            else chopperDropMunitions(chopper);
            if (chopper->result != WORLD_SERVICES_OK) return;
            ++chopper->drops;
            ++chopper->totalDrops;
            chopper->attackSeconds = 25.0f;
            const ChopperAttackProfile* profile = &chopper->environment.profiles[chopper->attackProfile];
            chopper->dropDelay = profile->dropDelay;
            if (chopper->drops >= profile->dropLimit) {
                chopper->phase = 0;
                return;
            }
        }
    }
    if (chopper->attackSeconds == 0.0f) chopper->phase = 0;
    else chopperPlanPathGoal(chopper, goal, &chopper->departure, 1);
}

static int32_t chopperPlanGoalWithDestination35(Chopper* chopper,float goal[3],float actualDestination[2])
{
    if (!chopper->target || !chopper->target->car || !chopper->target->movement ||
        !chopper->target->movement->bindings.state || !chopper->target->driver ||
        !chopper->environment.navigation || !chopper->environment.profiles ||
        chopper->attackProfile < 0 || (size_t)chopper->attackProfile >= chopper->environment.profileCount) {
        chopperFailure(chopper,"plan.bindings",WORLD_SERVICES_INVALID_BINDING);
        return 1;
    }
    const int32_t sourcePreviousPhase=chopper->phase;
    chopper->attackSeconds -= 0.1f;
    if (chopper->attackSeconds < 0.0f) chopper->attackSeconds = 0.0f;
    float height = 0.0f;
    uint32_t flags = 0;
    int32_t found = 0;
    if (chopper->phase != 5) {
        const VehicleState* target = chopper->target->movement->bindings.state;
        vectorMultiplyAdd2(goal, target->position, target->velocity, 0.3f);
        found = chopperNavigationQuery(chopper,goal,&height,&flags);
    }
    if (chopper->phase != 3) {
        chopperRefreshCurrentRoad(chopper);
        if (chopper->result != WORLD_SERVICES_OK) return 1;
    }
    goal[2] = -1.0f;
    if (chopper->phase == 4) {
        chopperAttackGoal(chopper, goal);
        if (chopper->result != WORLD_SERVICES_OK) return 1;
    } else if (chopper->phase == 1 || chopper->phase == 2) {
        if (found) {
            const float x = goal[0] - chopper->position[0], y = goal[1] - chopper->position[1];
            const float xx = x * x, yy = y * y;
            if (sqrtf(xx + yy) < 60.0f || chopper->attackSeconds == 0.0f) chopper->phase = 0;
        }
        if (chopper->phase == 1) {
            float station[3];chopperSourceStationPoint36(chopper,station);
            const float x = chopper->position[0] - station[0];
            const float y = chopper->position[1] - station[1];
            const float xx = x * x, yy = y * y;
            if (sqrtf(xx + yy) < 30.0f) {
                chopper->phase = 2;
                chopper->attackSeconds = 45.0f;
            }
            if (chopper->phase == 2) {
                goal[0] = station[0];
                goal[1] = station[1];
            } else chopperPlanPathGoal(chopper, goal, &chopper->departure, 1);
        }
    } else if (chopper->phase == 3) {
        if (chopperEnterCorridor(chopper, goal, found, flags, height)) return 1;
    } else if (chopper->phase == 5) {
        if (chopperLeaveCorridor(chopper, goal)) return 1;
    }
    if (chopper->result != WORLD_SERVICES_OK) return 1;
    if (chopper->phase == 0)
        chopperFollowGoal(chopper, goal, found, flags);
    if (chopper->result != WORLD_SERVICES_OK) return 1;
    chopperKeepGoalClearance(chopper, goal);
    if(chopperUsesSourceOwner35(chopper)) {
        if(chopperBindNativeSourceGoal35(chopper,goal,actualDestination))return 1;
        chopperDestinationToLocal(chopper,goal);return 0;
    }
    if(chopperUsesSourceTarget32(chopper)) {
        if(chopperSourcePlanTarget32(chopper,goal,sourcePreviousPhase,actualDestination))return 1;
        chopperDestinationToLocal(chopper,goal);return 0;
    }
    const bool attackAirTransit=chopperUsesSourceAir(chopper) &&
        chopper->environment.route->nativePreparedInputVersion>=29u && chopper->phase==4 && chopper->departure.pose &&
        (chopper->environment.route->nativePreparedInputVersion>=30u ||
         std::hypot(chopper->departure.pose->position[0]-chopper->position[0],
            chopper->departure.pose->position[1]-chopper->position[1])>=chopperPlanningLookahead(chopper));
    const bool attackDirect=attackAirTransit && chopperSourceAttackHasDirectFlight(chopper,chopper->departure.pose->position);
    if(attackDirect) {
        goal[0]=chopper->departure.pose->position[0];goal[1]=chopper->departure.pose->position[1];
        if(chopper->environment.route->nativePreparedInputVersion>=30u) {
            // PlanPathGoal attaches targetSpeed+30 only to an INTERMEDIATE
            // road node. This adapter has replaced that node with the final
            // work station, so it must restore the final-goal speed operand.
            // Otherwise native ChooseAcceleration keeps full forward speed
            // through the station instead of braking there by distance.
            goal[2]=-1.0f;
        }
        // Reacquire from the actual aircraft after this finite off-PHG leg,
        // rather than projecting a stale retained component into the past.
        chopper->sourceAirTransit=2; // finite-geometry-cleared direct air leg; state1 remains an unreachable PHG component
    }
    if(chopperUsesSourceAir(chopper) && (chopper->phase==0 || (attackAirTransit && !attackDirect))) {
        const VehicleState* target=chopper->target->movement->bindings.state;
        float predicted[2];vectorMultiplyAdd2(predicted,target->position,target->velocity,0.3f);
        const float dx=predicted[0]-chopper->position[0],dy=predicted[1]-chopper->position[1];
        const bool canReplace=!(goal[0]==chopper->position[0] && goal[1]==chopper->position[1]) &&
            sqrtf(dx*dx+dy*dy)>=chopperPlanningLookahead(chopper);
        const bool groundTransit=chopper->environment.route->nativePreparedInputVersion>=28u;
        if(groundTransit || canReplace) {
            // Native hold, close approach, attack, reposition and departure
            // goals retain their actual phase/range meaning. Only cruise
            // transit is routed through the separate connected air graph.
            // PHG projects the pursuit TARGET, as the source PC destination
            // binding does. The native ground goal has already been reduced
            // to a local road lookahead; projecting that intermediate point
            // again can turn the aircraft back towards its own air station.
            // Native26 recordings retain the previously recorded operand.
            const bool pursuitDestination=chopper->environment.route->nativePreparedInputVersion>=27u;
            // The PS2 attack controller still owns its chosen work station,
            // speed and drop gates. On PC maps its TRANSIT uses the authored
            // air network, rather than following each ground-road hairpin.
            // Native29 hands close work back at30m. Native30 retains an
            // admitted direct leg to the same final work station, allowing
            // the unchanged native distance controller to brake there.
            const float destination[3]={attackAirTransit?chopper->departure.pose->position[0]:pursuitDestination?predicted[0]:goal[0],
                attackAirTransit?chopper->departure.pose->position[1]:pursuitDestination?predicted[1]:goal[1],
                attackAirTransit?chopper->departure.pose->position[2]:target->position[2]};AerialSourceProjection airGoal{};
            if(!chopperUpdateSourceAir(chopper)) {
                chopperFailure(chopper,"plan.cursor",WORLD_SERVICES_INVALID_BINDING);return 1;
            }
            bool planned=false;
            if(groundTransit) {
                auto cursor=chopper->sourceAir;
                const auto acquire=[&] {
                    const float unit[2]={1,0};float forward[2];chopperRotate2(forward,unit,chopper->yaw);
                    return aerialNavigationSourceAcquire(chopper->environment.navigation,chopper->position,forward,&cursor);
                };
                if(chopper->sourceAirTransit && !acquire()) {
                    chopperFailure(chopper,"plan.transit.acquire",WORLD_SERVICES_INVALID_BINDING);return 1;
                }
                auto status=aerialNavigationSourcePlanPursuit(chopper->environment.navigation,&cursor,destination,
                    chopperPlanningLookahead(chopper),&airGoal);
                if(status==2 && !chopper->sourceAirTransit) {
                    if(!acquire()) {
                        chopperFailure(chopper,"plan.transit.acquire",WORLD_SERVICES_INVALID_BINDING);return 1;
                    }
                    status=aerialNavigationSourcePlanPursuit(chopper->environment.navigation,&cursor,destination,
                        chopperPlanningLookahead(chopper),&airGoal);
                }
                if(!status) {
                    chopperFailure(chopper,"plan.transit.route",WORLD_SERVICES_INVALID_BINDING);return 1;
                }
                // An unreachable source component is not an instruction to
                // orbit it. Retain the PS2 goal already computed above. The
                // flight body is never moved/recovered by this adapter.
                chopper->sourceAirTransit=status==2;
                if(status==1){chopper->sourceAir=cursor;planned=true;}
            } else {
                if(!aerialNavigationSourcePlan(chopper->environment.navigation,&chopper->sourceAir,destination,
                    chopperPlanningLookahead(chopper),&airGoal)) {
                    chopperFailure(chopper,"plan.route",WORLD_SERVICES_INVALID_BINDING);return 1;
                }
                planned=true;
            }
            // goal[2] is native SPEED, not world Z.
            bool finalApproach=false;
            if(groundTransit && planned) {
                AerialSourceProjection destinationOwner{};
                if(aerialNavigationSourceProject(chopper->environment.navigation,destination,&destinationOwner))
                    finalApproach=airGoal.section==destinationOwner.section &&
                        airGoal.arcDistance==destinationOwner.arcDistance;
            }
            // An air route can finish beside/above the actual car. Once
            // its authored destination is reached, retain the existing PS2
            // final approach; do not pin the aircraft to that offset point.
            if(finalApproach) {
                // Imported ground anchors can be farther apart/from the PDP
                // car than PAL's local approach. Use the ORIGINAL predicted
                // car operand once the air route is finished, not another
                // ground intermediary that can leave the aircraft hovering.
                goal[0]=destination[0];goal[1]=destination[1];
            } else if(planned && (canReplace || attackAirTransit)){goal[0]=airGoal.position[0];goal[1]=airGoal.position[1];}
        }
    }
    chopperDestinationToLocal(chopper, goal);
    return 0;
}

int32_t chopperPlanGoal(Chopper* chopper,float goal[3])
{
    return chopperPlanGoalWithDestination35(chopper,goal,nullptr);
}

void chopperCreateMunition(Chopper* chopper, const float frame[16], float spread)
{
    ChopperMunitionRegistry* registry = chopper->environment.munitions;
    if (!registry || !chopper->target || !chopper->target->movement ||
        !chopper->target->movement->bindings.state) {
        chopperFailure(chopper,"munition.bindings",WORLD_SERVICES_INVALID_BINDING);
        return;
    }
    const CarMovement* target = chopper->target->movement;
    if (target->bindings.player && 30.0f < target->bindings.state->speed) {
        if (!registry->bindings.replay) {
            chopperFailure(chopper,"munition.replay",WORLD_SERVICES_INVALID_BINDING);
            return;
        }
        replayManagerAddHighlight(registry->bindings.replay, 4.0f);
    }
    const ChopperAttackProfile* profile = &chopper->environment.profiles[chopper->attackProfile];
    float velocity[4] = {0, 0, 0, 0};
    ChopperMunition* actor;
    if (profile->munitionKind == CHOPPER_MUNITION_ROCKET) {
        chopperRocketLaunchVelocity(chopper, velocity, frame + 12);
        actor = chopperRocketCreate(registry);
        if (actor) chopperRocketLaunch(actor, frame, velocity, chopper->target);
    } else {
        if(chopperUsesSourceAttack44(chopper) && chopper->environment.route->nativePreparedInputVersion>=50u) {
            float height;
            if(!chopperSourceBombFallHeight50(chopper,height))return;
            chopperBombLaunchAtHeight50(chopper,velocity,spread,height);
        } else chopperBombLaunchVelocity(chopper, velocity, spread);
        actor = profile->munitionKind == CHOPPER_MUNITION_SMOKE_BOMB ?
            chopperSmokeBombCreate(registry) : chopperSpikeBombCreate(registry);
        if (actor) chopperMunitionSetTransform(actor, frame, velocity);
    }
    if (!actor) chopperFailure(chopper,"munition.factory",registry->result);
}

void chopperDropMunitions(Chopper* chopper)
{
    if(!chopperSourceAttackAdmitted37(chopper))return;
    chopperDropMunitionsAdmitted(chopper);
}

static void chopperDropMunitionsAdmitted(Chopper* chopper)
{
    if (!chopper->environment.profiles || chopper->attackProfile < 0 ||
        (size_t)chopper->attackProfile >= chopper->environment.profileCount) {
        chopper->result = WORLD_SERVICES_INVALID_BINDING;
        return;
    }
    const ChopperAttackProfile* profile = &chopper->environment.profiles[chopper->attackProfile];
    const int32_t count = profile->projectilesPerDrop;
    float frame[16];
    memcpy(frame, chopper->frame, sizeof(frame));
    if (count == 1) {
        if (profile->munitionKind == CHOPPER_MUNITION_ROCKET) {
            frame[14] = frame[14] - 1.4700000286102295f;
            float offset[2] = {0.05999999865889549f,
                chopper->launchPattern < 2 ? 1.2999999523162842f : 1.619999885559082f};
            if (chopper->launchPattern % 2 == 1) offset[1] = -offset[1];
            chopperRotate2(offset, offset, chopper->yaw);
            frame[12] = frame[12] + offset[0];
            frame[13] = frame[13] + offset[1];
            ++chopper->launchPattern;
            if (chopper->launchPattern == 4) chopper->launchPattern = 0;
        } else frame[14] = frame[14] - 2.299999952316284f;
        float spread = profile->spread;
        if (0.0f < spread) {
            if (!chopper->environment.world) {
                chopper->result = WORLD_SERVICES_INVALID_BINDING;
                return;
            }
            const float variation = worldRandomFloat(chopper->environment.world, spread);
            spread = variation - spread * 0.5f;
        }
        chopperCreateMunition(chopper, frame, spread);
        return;
    }
    float offset[2] = {0, -(float)(count - 1)};
    chopperRotate2(offset, offset, chopper->yaw);
    const float scale = finiteRatio(-2.0f, (float)count);
    const float halfSpread = profile->spread * 0.5f;
    frame[12] = frame[12] + offset[0];
    frame[13] = frame[13] + offset[1];
    frame[14] = frame[14] - 2.299999952316284f;
    offset[0] = offset[0] * scale;
    offset[1] = offset[1] * scale;
    float spread = (-halfSpread) * (float)(count - 1);
    for (int32_t index = 0; index < count; ++index) {
        chopperCreateMunition(chopper, frame, spread);
        if (chopper->result != WORLD_SERVICES_OK) return;
        frame[12] = frame[12] + offset[0];
        frame[13] = frame[13] + offset[1];
        spread = spread + profile->spread;
    }
}

static void chopperBombLaunchAtHeight50(const Chopper* chopper,float output[4],float spread,float height)
{
    const ChopperAttackProfile* profile = &chopper->environment.profiles[chopper->attackProfile];
    output[0] = profile->lateralLaunchSpeed;
    output[2] = profile->launchSpeed;
    const float fallTime = finiteRatio(height, profile->launchSpeed);
    output[1] = finiteRatio(spread, fallTime);
    chopperRotate2(output, output, chopper->yaw);
}

void chopperBombLaunchVelocity(const Chopper* chopper, float output[4], float spread)
{
    chopperBombLaunchAtHeight50(chopper,output,spread,chopper->groundHeight-chopper->position[2]);
}

void chopperRocketLaunchVelocity(const Chopper* chopper, float output[4], const float origin[4])
{
    for (int lane = 0; lane < 4; ++lane) output[lane] = chopper->target->car->position[lane] - origin[lane];
    const ChopperAttackProfile* profile = &chopper->environment.profiles[chopper->attackProfile];
    vectorSetLength3(output, output, profile->launchSpeed);
}

int32_t chopperUpdateSound(Chopper* chopper)
{
    if (!chopper || !chopper->sound) return 0;
    return chopper->sound->Update(1.0f, 0, 1.0f) == WORLD_AUDIO_OK;
}

// PAL1EAD80..1EADAC: dispatch to the existing child, without another mute
// state or replacing the actual ChopperSound/Sound3d owner.
int32_t chopperMuteSound(Chopper* chopper,int32_t muted)
{
    if (!chopper || !chopper->sound)return 0;
    return chopper->sound->Pause(muted)==WORLD_AUDIO_OK;
}

// Individual full PAL identities in proof_attempt03.json. Retired ChopperPhase.c.
void chopperPlace(Chopper* chopper, const float point[2], float height)
{
    chopper->sourceAirTransit=0;
    chopper->sourceClimbTarget=std::numeric_limits<float>::lowest();
    chopper->sourceDesiredSpeed40=chopper->sourceThrottle40=0.0f;
    if (!chopper->target || !chopper->target->movement || !chopper->target->movement->bindings.state) {
        chopper->result = WORLD_SERVICES_INVALID_BINDING;
        return;
    }
    if (!chopper->sound || chopper->sound->Activate(1)!=WORLD_AUDIO_OK) {
        chopper->result=WORLD_SERVICES_OWNER_FAILURE;return;
    }
    const VehicleState* target = chopper->target->movement->bindings.state;
    chopper->position[0] = point[0];
    chopper->position[1] = point[1];
    chopper->position[2] = height;
    chopper->yaw = (float)target->heading * 0.0054931640625f;
    if(chopperUsesSourceAir(chopper)) {
        float forward[2];const float unit[2]={1,0};chopperRotate2(forward,unit,chopper->yaw);
        if(!aerialNavigationSourceAcquire(chopper->environment.navigation,chopper->position,forward,&chopper->sourceAir)) {
            chopper->result=WORLD_SERVICES_INVALID_BINDING;return;
        }
    } else aerialNavigationSourceCursorReset(&chopper->sourceAir);
    chopper->pitch = chopper->desiredPitch = 0.0f;
    chopper->roll = chopper->desiredRoll = 0.0f;
    chopper->horizontalSpeed = 0.0f;
    chopper->routeLocation.node = NULL;
    trackRouteUpdateLocation(chopper->environment.route, &chopper->routeLocation, chopper->position);
    terrainSurfaceUpdate(&chopper->terrain, chopper->position, 1.0f, NULL);
    // Imported native35 owns its own PC body-ground context from entry.
    // TerrainSurfaceUpdate collects interest polygons but does not seed a
    // PCW/layer; the following RefreshGround performs that first selection.
    // PC reset_body_ground uses the actual aircraft position, not the lower
    // followed car's road. Keep PAL's target-height seed through native34.
    chopper->groundHeight = chopperUsesSourceOwner35(chopper)?chopper->position[2]:target->position[2];
    chopperRefreshGround(chopper);
    chopperResetCurrentRoad(chopper);
    chopperBuildFrame(chopper);
}

void chopperHide(Chopper* chopper)
{
    chopper->visible = 0;
    if (!chopper->sound || chopper->sound->Activate(0)!=WORLD_AUDIO_OK) {
        chopper->result=WORLD_SERVICES_OWNER_FAILURE;return;
    }
    if(chopper->ownedState)chopper->ownedState->model->hasFrame=0;
    terrainSurfaceReset(&chopper->terrain);
}

int32_t chopperEnterCorridor(Chopper* chopper, float goal[3], int32_t corridorFound,
    uint32_t flags, float corridorHeight)
{
    if (!corridorFound || (flags & 2u)) return 1;
    float sourceEntry[3]{};bool sourceEntryBound=false;
    if(chopperUsesNativeSourcePaths36(chopper)) {
        // PHG entry and pursuit must project the same destination layer.
        // A HeliSheet support+clearance height can select a different
        // disconnected path, causing immediate enter->unreachable->hide.
        const float targetHeight=chopper->environment.route->nativePreparedInputVersion>=46u ?
            chopper->target->movement->bindings.state->position[2]:corridorHeight;
        const auto* actualTarget=chopper->target->movement->bindings.state->position;
        // Native46 retained the actual target Z. Native49 also binds XY
        // from that same target: a .3s PAL lead can already belong to a
        // different component while the followed car has not crossed it.
        const bool actualOwner=chopper->environment.route->nativePreparedInputVersion>=49u;
        const float requested[3]{actualOwner?actualTarget[0]:goal[0],actualOwner?actualTarget[1]:goal[1],targetHeight};
        AerialSourceProjection entry{};
        if(!aerialNavigationSourceProject(chopper->environment.navigation,requested,&entry)) {
            chopperFailure(chopper,"native36.entry.path",WORLD_SERVICES_INVALID_BINDING);return 1;
        }
        goal[0]=entry.position[0];goal[1]=entry.position[1];
        std::copy_n(entry.position,3,sourceEntry);sourceEntryBound=true;
        float support;
        corridorHeight=entry.position[2]-3.0f;
        if(aerialNavigationQuery(chopper->environment.navigation,goal,&support,nullptr))
            corridorHeight=std::max(corridorHeight,support);
    }
    const bool sourcePCEntry58=chopperUsesSourceControls40(chopper) &&
        chopper->environment.route->nativePreparedInputVersion>=58u;
    bool sourceParklandEntry55=false;
    if(!sourcePCEntry58 && chopperUsesSourceControls40(chopper) && chopper->environment.route->nativePreparedInputVersion>=55u) {
        const auto& carBindings=hp2::WorldCarBindings(*chopper->environment.world);
        const auto* settings=carBindings.frame?carBindings.frame->settings:nullptr;
        sourceParklandEntry55=settings && settings->selectedScenario>=83 && settings->selectedScenario<=88;
    }
    // PC activate_chase_helicopter adds the source5.5m spawn clearance.
    // Feeding PAL's150m entry offset into the PC gain2 altitude actuator
    // creates a roughly300m/s first descent on every component re-entry.
    // Native58 applies the same source activation boundary to every PC
    // family. Older recordings retain their Parkland-only admission.
    chopperPlace(chopper, goal, corridorHeight + (sourcePCEntry58 || sourceParklandEntry55?5.5f:150.0f));
    if (chopper->result != WORLD_SERVICES_OK) return 1;
    if(chopperUsesSourceAir(chopper) && chopper->environment.route->nativePreparedInputVersion>=30u) {
        // The native +150m entry offset belongs to the aircraft body, not to
        // an authored PC air-path layer. Acquiring PHG from that elevated
        // body can choose a different disconnected component above the same
        // road. Bind from the admitted entry sheet, keeping the actual body,
        // native entry descent and source nearest-segment contract intact.
        const float entry[3]{goal[0],goal[1],chopperUsesSourceFlight37(chopper) && sourceEntryBound ? sourceEntry[2] : corridorHeight};
        const float unit[2]{1,0};float forward[2];chopperRotate2(forward,unit,chopper->yaw);
        if(!aerialNavigationSourceAcquire(chopper->environment.navigation,entry,forward,&chopper->sourceAir)) {
            chopperFailure(chopper,"entry.cursor",WORLD_SERVICES_INVALID_BINDING);return 1;
        }
    }
    chopper->phase = 0;
    chopper->downwashEnabled = (int32_t)((flags ^ 1u) & 1u);
    chopper->verticalVelocity = -25.0f;
    return 0;
}

int32_t chopperLeaveCorridor(Chopper* chopper, float goal[3])
{
    float height;
    uint32_t flags;
    if (chopperNavigationQuery(chopper,chopper->position,&height,&flags)) {
        if (height + 150.0f <= chopper->position[2]) {
            chopperHide(chopper);
            if (chopper->result != WORLD_SERVICES_OK) return 1;
            chopper->phase = 6;
            return 1;
        }
        if (!(flags & 2u) || chopper->verticalVelocity != 0.0f) {
            chopper->verticalVelocity = 25.0f;
            goal[0] = chopper->position[0];
            goal[1] = chopper->position[1];
            return 0;
        }
    }
    CarRecoverySelection last = chopper->current;
    CarRecoverySelection next = chopper->current;
    for (;;) {
        if (driverRoadNextPose(chopper->environment.road, &next) != CAR_DRIVER_OK) {
            chopper->result = WORLD_SERVICES_OWNER_FAILURE;
            return 1;
        }
        if (!next.pose) break;
        last = next;
        const float x = next.pose->position[0] - chopper->position[0];
        const float y = next.pose->position[1] - chopper->position[1];
        const float xx = x * x, yy = y * y;
        if (30.0f < sqrtf(xx + yy)) break;
    }
    goal[0] = last.pose->position[0];
    goal[1] = last.pose->position[1];
    goal[2] = 50.0f;
    return 0;
}

void chopperFollowGoal(Chopper* chopper, float goal[3], int32_t corridorFound, uint32_t flags)
{
    if (chopper->verticalVelocity != 0.0f && ((flags & 2u) || !corridorFound)) {
        goal[0] = chopper->position[0];
        goal[1] = chopper->position[1];
        return;
    }
    const float x = goal[0] - chopper->position[0];
    const float y = goal[1] - chopper->position[1];
    const float xx = x * x, yy = y * y;
    const int32_t close = sqrtf(xx + yy) < chopperPlanningLookahead(chopper);
    if (!chopper->target || !chopper->target->driver) {
        chopper->result = WORLD_SERVICES_INVALID_BINDING;
        return;
    }
    const CarRecoveryGroup* group = carDriverCurrentGroup(chopper->target->driver, 1);
    const CarRecoveryPose* pose = carDriverCurrentPose(chopper->target->driver, 1);
    if (!group || !pose) {
        chopperConstrainCurrentGoal(chopper, goal);
        return;
    }
    const CarRecoveryPose* following = carRecoveryFirstFollowingPose(group, goal, pose);
    if (following) pose = following;
    if (corridorFound && close) {
        if (20.0f < chopper->horizontalSpeed) {
            const float alongX = (goal[0] - pose->position[0]) * pose->direction[0];
            const float alongY = (goal[1] - pose->position[1]) * pose->direction[1];
            carRoadPreviewPointXY(pose, goal, alongX + alongY, 0.0f);
        }
        return;
    }
    const CarRecoverySelection selection = {group, pose};
    if ((!corridorFound && (pose->flags & 0x4000u)) || chopperIsGroupBehind(chopper, group))
        chopperChooseRepositionGoal(chopper, goal, &selection);
    else if (!close)
        chopperPlanPathGoal(chopper, goal, &selection, chopperTargetBehind(chopper));
    else chopperConstrainGoalToCorridor(chopper, goal, &selection);
}

// Chopper planning uses the live pursuit and road state.
static float planarDistance(const float first[2], const float second[2])
{
    const float x = first[0] - second[0];
    const float y = first[1] - second[1];
    const float xx = x * x;
    const float yy = y * y;
    return sqrtf(xx + yy);
}

void chopperResetCurrentRoad(Chopper* chopper)
{
    CarRecoverySelection selected;
    if (carRecoverySelectPose(&selected, chopper->environment.road, chopper->position, 0, 6, 0.0f))
        chopper->current = selected;
}

void chopperRefreshCurrentRoad(Chopper* chopper)
{
    const CarRecoveryGroup* group = chopper->current.group;
    const CarRecoveryPose* pose = carRecoveryFindInGroup(chopper->environment.road, group,
        chopper->position, 24.0f, 0.0f, 6);
    if (!pose && (chopper->current.pose->flags & 255u) != 255u) {
        const CarRecoveryConnection* connection = carRecoveryPointConnection(chopper->environment.road,
                                                                             chopper->current.pose);
        group = carRecoveryConnectionGroup(chopper->environment.road, connection);
        pose = carRecoveryFindInGroup(chopper->environment.road, group, chopper->position, 24.0f, 0.0f, 6);
    }
    if (pose) chopper->current = CarRecoverySelection{group, pose};
    else chopperResetCurrentRoad(chopper);
}

int32_t chopperBacktrackToBranch(const Chopper* chopper, CarRecoverySelection* selection, int32_t forward)
{
    int32_t count = 0;
    const int32_t reverse = forward ^ 1;
    for (;;) {
        const int32_t walked = carRecoveryAdvanceToConnection(selection, reverse);
        const CarRecoveryConnection* connection;
        if (!walked) return 0;
        count += walked;
        connection = carRecoveryPointConnection(chopper->environment.road, selection->pose);
        selection->group = carRecoveryConnectionGroup(chopper->environment.road, connection);
        selection->pose = carRecoveryConnectionPose(chopper->environment.road, connection);
        if ((connection->flags & 7u) != 2u) return count;
        ++count;
        selection->pose = carRecoveryAdjacentPose(selection->group, selection->pose, reverse);
    }
}

int32_t chopperFindNearbyAlternative(const Chopper* chopper, CarRecoverySelection* output,
                                    const CarRecoverySelection* current, int32_t forward,
                                    float maximumDistance)
{
    int32_t remaining;
    *output = *current;
    remaining = chopperBacktrackToBranch(chopper, output, forward);
    if (!remaining) return 0;
    remaining *= 2;
    while (remaining) {
        if (planarDistance(output->pose->position, chopper->position) < maximumDistance) return 1;
        output->pose = carRecoveryAdjacentPose(output->group, output->pose, forward);
        if (!output->pose) return 0;
        --remaining;
    }
    return 0;
}

float chopperPlanningLookahead(const Chopper* chopper)
{
    const float distance = chopper->horizontalSpeed * 0.1f;
    return distance < 30.0f ? 30.0f : distance;
}

void chopperPlanPathGoal(Chopper* chopper, float goal[3], const CarRecoverySelection* destination,
                          int32_t forward)
{
    CarRecoverySelection path[5];
    CarRecoverySelection alternative;
    const float lookahead = chopperPlanningLookahead(chopper);
    const int32_t distant = lookahead < planarDistance(chopper->current.pose->position, chopper->position);
    int32_t count;
    int32_t selected;
    if (chopper->current.pose == destination->pose || distant) {
        if (distant) chopperSetGoalSpeed(chopper, goal);
        chopperSetCurrentGoal(chopper, goal);
        return;
    }
    count = carRecoveryBuildPath(chopper->environment.road, &chopper->current, destination,
                                 path, 5, forward, 1);
    if (!count && chopperFindNearbyAlternative(chopper, &alternative, &chopper->current, forward, lookahead))
        count = carRecoveryBuildPath(chopper->environment.road, &alternative, destination, path, 5, forward, 1);
    if (!count) return;
    for (selected = 0; selected < count; ++selected) {
        if (path[selected].pose == destination->pose ||
            lookahead < planarDistance(path[selected].pose->position, chopper->position)) break;
    }
    if (selected == count) selected = count - 1;
    if (path[selected].pose != destination->pose) chopperSetGoalSpeed(chopper, goal);
    goal[0] = path[selected].pose->position[0];
    goal[1] = path[selected].pose->position[1];
}

void chopperConstrainGoalToCorridor(const Chopper* chopper, float goal[3],
                                    const CarRecoverySelection* road)
{
    const CarRecoveryPose* pose = road->pose;
    const float x = goal[0] - pose->position[0];
    const float y = goal[1] - pose->position[1];
    const float acrossFirst = x * pose->direction[1];
    const float acrossSecond = y * pose->direction[0];
    const float alongFirst = x * pose->direction[0];
    const float alongSecond = y * pose->direction[1];
    float across = (acrossFirst - acrossSecond) * 0.7f;
    float along = alongFirst + alongSecond;
    do {
        along *= 0.7f;
        carRoadPreviewPointXY(pose, goal, along, across);
        if (chopperNavigationQuery(const_cast<Chopper*>(chopper),goal,NULL,NULL)) break;
        across *= 0.7f;
    } while (1);
}

void chopperConstrainCurrentGoal(const Chopper* chopper, float goal[3])
{
    chopperConstrainGoalToCorridor(chopper, goal, &chopper->current);
}

void chopperChooseRepositionGoal(Chopper* chopper, float goal[3],
                                 const CarRecoverySelection* first)
{
    CarRecoverySelection selection = *first;
    for (;;) {
        const CarRecoveryConnection* connection;
        const CarRecoveryPose* nearest;
        if (!selection.pose) {
            chopperConstrainCurrentGoal(chopper, goal);
            return;
        }
        if ((selection.pose->flags & 0x4000u) || (selection.pose->flags & 255u) == 255u) {
            if (driverRoadNextPose(chopper->environment.road, &selection) != CAR_DRIVER_OK) {
                chopper->result = WORLD_SERVICES_OWNER_FAILURE;
                return;
            }
            continue;
        }
        connection = carRecoveryPointConnection(chopper->environment.road, selection.pose);
        if (connection->flags & 16u) {
            if (driverRoadNextPose(chopper->environment.road, &selection) != CAR_DRIVER_OK) {
                chopper->result = WORLD_SERVICES_OWNER_FAILURE;
                return;
            }
            continue;
        }
        if (connection->flags & 8u) chopper->departure = selection;
        else {
            chopper->departure.group = carRecoveryConnectionGroup(chopper->environment.road, connection);
            chopper->departure.pose = carRecoveryConnectionPose(chopper->environment.road, connection);
        }
        nearest = carRecoveryFindInGroup(chopper->environment.road, chopper->departure.group,
                                         chopper->position, 400.0f, 0.0f, 0);
        if (nearest && chopper->departure.pose < nearest) {
            chopper->departure = chopper->current;
            chopperSetCurrentGoal(chopper, goal);
            return;
        }
        chopper->phase = 1;
        chopper->attackSeconds = 60.0f;
        chopperPlanPathGoal(chopper, goal, &chopper->departure, 1);
        return;
    }
}

int32_t chopperKeepGoalClearance(Chopper* chopper, float goal[3])
{
    int32_t attempt;
    for (attempt = 0; attempt < 3; ++attempt) {
        const int32_t behind = chopperNavigationProbe(chopper, goal[0] - 4.5f, goal[1]);
        const int32_t ahead = chopperNavigationProbe(chopper, goal[0] + 4.5f, goal[1]);
        const int32_t right = chopperNavigationProbe(chopper, goal[0], goal[1] + 4.5f);
        const int32_t left = chopperNavigationProbe(chopper, goal[0], goal[1] - 4.5f);
        int32_t changed = 0;
        if (!behind && ahead) { goal[0] += 1.5f; changed = 1; }
        else if (!ahead && behind) { goal[0] -= 1.5f; changed = 1; }
        if (!right && left) { goal[1] -= 1.5f; changed = 1; }
        else if (!left && right) { goal[1] += 1.5f; changed = 1; }
        if (!changed) return 1;
    }
    return 0;
}

int32_t chopperIsGroupBehind(const Chopper* chopper, const CarRecoveryGroup* group)
{
    CarRecoverySelection previous = chopper->current;
    if (chopper->current.group == group) return 0;
    if (!chopperBacktrackToBranch(chopper, &previous, 1)) return 0;
    return previous.group == group;
}

// Released attack profile data and the remaining original Chopper methods.
const ChopperAttackProfile* chopperAttackProfiles(size_t* count)
{
    static const ChopperAttackProfile profiles[]={
        {0,2,20,0,1,1,0,0},{1,2,-10,0,1,8,30,0.5f},{1,1.5f,-10,0,2,3,5,0.5f},
        {2,2,-10,0,1,1,0,0},{2,1,-10,0,1,2,4,1}};
    if (count) *count=sizeof(profiles)/sizeof(profiles[0]);
    return profiles;
}

int32_t chopperTargetBehind(const Chopper* chopper)
{
    const auto* route=chopper->environment.route;
    if(route->nativePreparedPaths && route->nativePreparedInputVersion>=28u &&
        (route->sourceRoadFlags&2u) && !route->sourceDriveCircuit)
        return chopper->routeLocation.distance-chopper->target->movement->routeLocation.distance<=0.0f;
    return trackWrappedDelta(chopper->environment.route->length,chopper->routeLocation.distance,
                               chopper->target->movement->routeLocation.distance)<=0.0f;
}

int32_t chopperShiftTarget(Chopper* chopper,ChopperTarget* target)
{
    if (chopper->forceFirstPlayerTarget) {
        Car* first=chopper->environment.world->carTable[0];
        for (size_t index=0;index<chopper->environment.targetCount;++index)
            if (chopper->environment.targets[index].car==first) { target=&chopper->environment.targets[index];break; }
    }
    if (!chopper->environment.navigation || !carRecoveryConnectionsAvailable(chopper->environment.road)) return 0;
    if (!target) {
        chopper->sourceClimbTarget=std::numeric_limits<float>::lowest();
        if (chopper->phase==3 || chopper->phase==6) { chopper->target=NULL;chopper->phase=6; }
        else chopper->phase=5;
    } else if (chopper->phase==3 || chopper->phase==6) { chopper->target=target;chopper->phase=3; }
    else return 0;
    chopper->planningCooldown=0;return 1;
}

void chopperChooseAttackDeparture(Chopper* chopper,float distance)
{
    CarRecoverySelection choices[5];
    const CarRecoveryGroup* group=carDriverCurrentGroup(chopper->target->driver,1);
    const CarRecoveryPose* pose=carDriverCurrentPose(chopper->target->driver,1);
    const int32_t count=carRecoveryFindFollowingBranches(chopper->environment.road,choices,5,group,pose,distance+24.0f,1);
    chopper->targetDistance=distance;
    for (int32_t index=0;index<count;++index)
        if (!(choices[index].pose->flags&0x4000u)) { chopper->departure=choices[index];break; }
}

void chopperAdvanceAttackDeparture(Chopper* chopper)
{
    CarRecoverySelection departure=chopper->departure;
    size_t remaining=0;
    if(chopperUsesSourceAttack44(chopper))for(size_t i=0;i<chopper->environment.road->groupCount;++i)
        remaining+=static_cast<size_t>(std::max(0,chopper->environment.road->groups[i].poseCount));
    for (;;) {
        uint32_t flags=0;
        if(!departure.pose) {chopper->result=WORLD_SERVICES_OWNER_FAILURE;return;}
        if(chopperUsesSourceAttack44(chopper)) {
            // A future workstation belongs to the immutable source road,
            // not the aircraft's current SIM streaming window/PHG segment.
            flags=aerialNavigationSourceRoadQuery(chopper->environment.navigation,departure.pose->position,nullptr)?0u:1u;
        } else if (!chopperNavigationQuery(chopper,departure.pose->position,NULL,&flags)) {
            chopper->result=WORLD_SERVICES_OWNER_FAILURE;return;
        }
        if (!(flags&1u) && (!chopperUsesSourceAttack44(chopper) ||
            chopperSourceAttackStation44(chopper,departure.pose))) break;
        if(chopperUsesSourceAttack44(chopper) && remaining--==0) {
            // No admitted station in the finite connected road: retain native
            // following and allow the next pursuit request, rather than loop.
            chopper->phase=0;return;
        }
        chopper->targetDistance+=departure.pose->segmentLength;
        if (driverRoadNextPose(chopper->environment.road,&departure)!=CAR_DRIVER_OK) {
            chopper->result=WORLD_SERVICES_OWNER_FAILURE;return;
        }
        if(chopperUsesSourceAttack44(chopper) && !departure.pose) {
            // A valid open sprint has no next pose at its terminal node.
            chopper->phase=0;return;
        }
    }
    chopper->departure=departure;
}

void chopperRefreshAttackDeparture(Chopper* chopper)
{
    if(chopperUsesSourceAttack44(chopper) && chopper->environment.route->nativePreparedInputVersion>=45u) {
        AerialSourceProjection target{};const auto* navigation=chopper->environment.navigation;
        if(aerialNavigationSourceCursorValid(navigation,&chopper->sourceAir) &&
            aerialNavigationSourceProject(navigation,chopper->target->movement->bindings.state->position,&target) &&
            navigation->sourceComponents[target.section]!=navigation->sourceComponents[chopper->sourceAir.currentSection]) {
            // The target has crossed to another authored air component.
            // Do not search a whole ground lap for an old-component station:
            // Dispatch the same native leave/re-enter transition as the
            // path planner's UNREACHABLE result. Following must not replace
            // this exit with a reposition station in the old component.
            if(!chopperShiftTarget(chopper,nullptr))
                chopperFailure(chopper,"native45.attack.leave",WORLD_SERVICES_OWNER_FAILURE);
            return;
        }
    }
    float distance=chopper->environment.profiles[chopper->attackProfile].leadSeconds*chopper->target->movement->bindings.state->speed;
    if (distance<100.0f) distance=100.0f;
    if (chopper->targetDistance+24.0f<distance) {
        chopperChooseAttackDeparture(chopper,distance);chopperAdvanceAttackDeparture(chopper);
    }
}

int32_t chopperStartAttack(Chopper* chopper,int32_t profile)
{
    if (chopper->phase) { if (chopper->target) chopperShiftTarget(chopper,chopper->target);return 0; }
    chopper->sourceClimbTarget=std::numeric_limits<float>::lowest();
    chopper->dropDelay=0;chopper->attackSeconds=25.0f;
    const float* target=chopper->target->car->position;
    const float x=target[0]-chopper->position[0],y=target[1]-chopper->position[1];
    const float xx=x*x,yy=y*y;
    chopper->phase=4;chopper->attackProfile=profile;chopper->drops=0;chopper->targetDistance=sqrtf(xx+yy);
    if (chopperTargetBehind(chopper)) chopper->targetDistance=-chopper->targetDistance;
    chopper->departure=chopper->current;
    chopper->previousTarget.group=carDriverCurrentGroup(chopper->target->driver,1);
    chopper->previousTarget.pose=carDriverCurrentPose(chopper->target->driver,1);
    chopperRefreshAttackDeparture(chopper);return chopper->phase==4;
}

void chopperNotifyHorn(Chopper* chopper)
{
    if (chopper && chopper->forceFirstPlayerTarget) chopperStartAttack(chopper,1);
}


void chopperToLocal(const Chopper* chopper,float output[2],const float input[2])
{
    chopperRotate2(output,input,360.0f-chopper->yaw);
}

void chopperDestinationToLocal(const Chopper* chopper,float point[2])
{
    point[0]-=chopper->position[0];point[1]-=chopper->position[1];chopperToLocal(chopper,point,point);
}

void chopperChooseAcceleration(Chopper* chopper,const float desired[3])
{
    float acceleration;
    if (desired[2]>0.0f && desired[0]>0.0f) acceleration=(desired[2]-chopper->horizontalSpeed)*10.0f;
    else acceleration=chopperResponseScale(desired[0]-chopper->horizontalSpeed*0.1f);
    const float minimum=chopperMinimumAcceleration(chopper);
    if (acceleration<minimum) acceleration=minimum;
    else if (acceleration>20.0f) acceleration=20.0f;
    chopper->forwardAcceleration=acceleration;
}

int32_t chopperTryTurnInPlace(Chopper* chopper,const float desired[2])
{
    const float x=desired[0]*desired[0],y=desired[1]*desired[1];
    if (!(fabsf(chopper->horizontalSpeed)<=0.001f) || !(sqrtf(x+y)<5.0f) ||
            !(chopper->forwardAcceleration<0.1f)) return 0;
    chopper->movementMode=1;
    float targetHeading;
    if (!chopper->phase) targetHeading=(float)chopper->target->movement->bindings.state->heading*0.0054931640625f;
    else {
        const float* target=chopper->target->movement->bindings.state->position;
        targetHeading=(float)vectorAtan2Angle(target[0]-chopper->position[0],target[1]-chopper->position[1])*0.0054931640625f;
    }
    chopperChooseTurnRate(chopper,chopperWrapDegrees(chopper->yaw-(360.0f-targetHeading)),1.0f);return 1;
}

int32_t chopperNavigationProbe(Chopper* chopper,float forward,float lateral)
{
    const float local[2]={forward,lateral};float point[2];chopperRotate2(point,local,chopper->yaw);
    point[0]+=chopper->position[0];point[1]+=chopper->position[1];
    if(chopperUsesSourceTarget33(chopper)) {
        const float destination[3]{point[0],point[1],chopper->position[2]};
        if(!chopperSourceSegmentClear(chopper,chopper->position,destination))return 0;
    }
    return chopperNavigationQuery(chopper,point,NULL,NULL);
}

void chopperAvoidCorridorEdges(Chopper* chopper)
{
    const float forecast=(chopper->horizontalSpeed+chopper->forwardAcceleration*0.05f)*0.1f;
    const float yaw=chopper->yawRate*0.05f,correction=chopper->horizontalSpeed*0.29999998211860657f;
    if (!chopperNavigationProbe(chopper,forecast,yaw+4.5f)) chopper->yawRate-=correction;
    else if (!chopperNavigationProbe(chopper,forecast,yaw-4.5f)) chopper->yawRate+=correction;
    if (!chopperNavigationProbe(chopper,forecast+4.5f,yaw)) chopper->forwardAcceleration-=correction;
}



int32_t chopperRefreshGround(Chopper* chopper)
{
    if(chopperUsesSourceGround39(chopper)) {
        int32_t material;
        chopper->groundHeight=chopperSourceElevation42(chopper,&chopper->terrain,chopper->position,&material,nullptr,true);
        return material;
    }
    const float point[4]={chopper->position[0],chopper->position[1],chopper->groundHeight,0};int32_t material;
    chopper->groundHeight=terrainSurfaceElevation(&chopper->terrain,point,&material,NULL,NULL);return material;
}

static bool chopperSourcePathDelta34(const Chopper* chopper,float elapsed,float delta[2])
{
    delta[0]=delta[1]=0.0f;
    const bool flight37=chopperUsesSourceFlight37(chopper);
    if((!chopperUsesSourceTarget34(chopper) && !flight37) || (!flight37 && chopper->sourceAirTransit) ||
            chopper->phase==3 || chopper->phase==5 || chopper->phase==6 ||
            !aerialNavigationSourceCursorValid(chopper->environment.navigation,&chopper->sourceAir))return false;
    // PC finish_ai -> finish_collision_pass -> update_collision_vehicle
    // samples the CURRENT path's nearest3D node (not its lookahead target),
    // removes the full3D along-tangent displacement and adds4*cross-track
    // correction to world velocity BEFORE integration. Omitting this owner
    // lets native ground-road steering cut outside the authored air path.
    const auto* navigation=chopper->environment.navigation;
    const auto& section=navigation->sourceSections[chopper->sourceAir.currentSection];
    uint32_t nearest=0;float best=std::numeric_limits<float>::max();
    for(uint32_t node=0;node<section.nodeCount;++node) {
        const auto& point=navigation->sourceNodes[section.firstNode+node];
        float squared=0.0f;
        for(unsigned axis=0;axis<3;++axis) {
            const float difference=point.position[axis]-chopper->position[axis];squared+=difference*difference;
        }
        if(squared<best){best=squared;nearest=node;}
    }
    const auto& node=navigation->sourceNodes[section.firstNode+nearest];
    const auto& first=navigation->sourceNodes[section.firstNode+(nearest+1<section.nodeCount?nearest:nearest-1)];
    const auto& last=navigation->sourceNodes[section.firstNode+(nearest+1<section.nodeCount?nearest+1:nearest)];
    float tangent[3],correction[3],squared=0.0f;
    for(unsigned axis=0;axis<3;++axis) {
        tangent[axis]=last.position[axis]-first.position[axis];squared+=tangent[axis]*tangent[axis];
        correction[axis]=node.position[axis]-chopper->position[axis];
    }
    if(squared>0.0f) {
        const float inverse=1.0f/std::sqrt(squared);for(float& value:tangent)value*=inverse;
    }
    const float along=(correction[0]*tangent[0]+correction[1]*tangent[1])+correction[2]*tangent[2];
    // PC GetPosition exposes(X,Y,-bodyZ); native importedXYZ is(X,-Z,Y).
    // Its explicit NEGATED source-Z correction therefore becomes the same
    // delta-minus-tangent*along operation in native horizontalY. Do not
    // apply the cross-track vertical component to the native25m/s owner.
    for(unsigned axis=0;axis<2;++axis)delta[axis]=(4.0f*(correction[axis]-tangent[axis]*along))*elapsed;
    return delta[0]!=0.0f || delta[1]!=0.0f;
}

static bool chopperConstrainSourceStep(Chopper* chopper,const float before[3],float elapsed)
{
    const float distance=std::hypot(chopper->position[0]-before[0],chopper->position[1]-before[1]);
    if(!chopperUsesFlightSupport28(chopper))return false;
    if(chopperUsesSourceTarget33(chopper)) {
        float currentProfile;bool heldForProfile=false;
        bool required=chopperSourceCurrentHeight34(chopper,chopper->position,currentProfile);
        if(chopperUsesSourceTarget34(chopper) && chopper->phase!=3 && chopper->phase!=5 && chopper->phase!=6) {
            float physicalMinimum;
            if(chopperSourceContactMinimum33(chopper,chopper->position,physicalMinimum)) {
                currentProfile=required?std::max(currentProfile,physicalMinimum):physicalMinimum;required=true;
            }
        }
        if(required && chopper->position[2]<currentProfile) {
            // This is feasibility of the ALREADY native-integrated step,
            // not a forecast height or a faster climb. Retain the admitted
            // native25*dt vertical component until XY can occupy its own
            // current PHG/physical5.5 minimum; collision still validates
            // that component. Actual SIM29.626/support35.126 at93 used to
            // admit XY at32.766 below its own requested contact clearance.
            chopper->position[0]=before[0];chopper->position[1]=before[1];
            chopper->forwardAcceleration=chopperMinimumAcceleration(chopper);chopper->planningCooldown=0.0f;
            heldForProfile=true;
        }
        const bool clear=chopperSourceSegmentClear(chopper,before,chopper->position)!=0;
        if(clear)return heldForProfile;
        if(chopperUsesSourceTarget34(chopper)) {
            const float vertical[3]{before[0],before[1],chopper->position[2]};
            const float horizontal[3]{chopper->position[0],chopper->position[1],before[2]};
            // Admit only a genuinely clear component of the ALREADY native-
            // integrated step. Blocking XY must not cancel a valid25m/s
            // climb; blocking Z must not cancel the native road exit from
            // below a roof. No target height, speed or position is invented.
            if(vertical[2]!=before[2] && chopperSourceSegmentClear(chopper,before,vertical)) {
                std::copy_n(vertical,3,chopper->position);
            } else if((horizontal[0]!=before[0] || horizontal[1]!=before[1]) &&
                chopperSourceSegmentClear(chopper,before,horizontal)) {
                std::copy_n(horizontal,3,chopper->position);chopper->verticalVelocity=0.0f;
            } else {
                std::copy_n(before,3,chopper->position);chopper->verticalVelocity=0.0f;
            }
            chopper->forwardAcceleration=chopperMinimumAcceleration(chopper);chopper->planningCooldown=0.0f;
            return true;
        }
        // A finite wall crossing requests the ORIGINAL native brake/edge
        // probes, not an ascent to the top of that wall. Height follows the
        // source XYZ/profile and actual below-body contact minimum only.
        std::copy_n(before,3,chopper->position);chopper->verticalVelocity=0.0f;
        chopper->forwardAcceleration=chopperMinimumAcceleration(chopper);chopper->planningCooldown=0.0f;
        return true;
    }
    if(!(distance>0.0f))return false;
    const bool rising=chopper->position[2]>=before[2];
    const float* low=rising?before:chopper->position;
    const float* high=rising?chopper->position:before;
    const float rise=std::abs(chopper->position[2]-before[2])/distance;
    const float unit[2]={0,4.5f};float lateral[2];chopperRotate2(lateral,unit,chopper->yaw);
    bool intersects=false;float maximum=-std::numeric_limits<float>::infinity();
    for(const int side:{-1,0,1}) {
        const float from[2]={low[0]+side*lateral[0],low[1]+side*lateral[1]};
        const float to[2]={high[0]+side*lateral[0],high[1]+side*lateral[1]};AerialSupportSweep sweep{};
        if(!aerialNavigationSourceSweep(chopper->environment.navigation,from,to,rise,&sweep))continue;
        intersects|=low[2]<sweep.requiredHeight;maximum=std::max(maximum,sweep.maximumHeight);
    }
    if(!intersects)return false;
    if(before[2]>=maximum) {
        // A descending segment may cross the roof just left even though its
        // endpoint is already clear. Constrain this descent to the finite
        // support, instead of accepting a collision between sample points.
        chopper->position[2]=std::max(chopper->position[2],maximum);
        chopper->verticalVelocity=0;
        return false;
    }
    // The current step cannot clear its finite obstacle at the native rise
    // rate. Keep its previous XY while gaining height, just as a native
    // vertical hold; this is collision admission, never a route teleport.
    chopper->position[0]=before[0];chopper->position[1]=before[1];
    chopper->sourceClimbTarget=std::max(chopper->sourceClimbTarget,maximum);
    chopper->position[2]=std::min(before[2]+25.0f*elapsed,maximum);
    chopper->verticalVelocity=25.0f;chopper->forwardAcceleration=chopperMinimumAcceleration(chopper);
    return true;
}

int32_t chopperAdmitSourceGroundStep41(Chopper* chopper,const float before[4])
{
    if(!chopperUsesSourceControls40(chopper) || chopper->environment.route->nativePreparedInputVersion<41u)return 0;
    const bool localPhysical42=chopper->environment.route->nativePreparedInputVersion>=42u;
    const float after[4]{chopper->position[0],chopper->position[1],chopper->position[2],0};
    // The common case stays on its owned finite plane. Avoid allocating a
    // second surface when the endpoint is still above that same polygon.
    const auto* cached=chopper->terrain.lastGround;
    if(!localPhysical42 && cached && cached->encoded && terrainPolygonContains(cached,after,nullptr)) {
        const auto index=cached->encoded-chopper->terrain.topology->polygons;
        if(index>=0 && static_cast<size_t>(index)<chopper->terrain.topology->importedGroundCount) {
            const auto& g=chopper->terrain.topology->importedGround[index];
            if(g.normal[2]!=0) {
                const double z=double(g.corners[0][2])-(((double(after[0])-g.corners[0][0])*g.normal[0]+
                    (double(after[1])-g.corners[0][1])*g.normal[1])/g.normal[2]);
                if(double(after[2])>=z)return 0;
            }
        }
    }
    float minimum[4]{},maximum[4]{},middle[2]{};
    for(unsigned axis=0;axis<3;++axis){minimum[axis]=std::min(before[axis],after[axis]);maximum[axis]=std::max(before[axis],after[axis]);}
    for(unsigned axis=0;axis<2;++axis)middle[axis]=(before[axis]+after[axis])*.5f;
    // A short movement query owns its decoded references. It must not clear
    // the live aircraft's selected plane/layer merely to collect neighbours.
    hp2::ScopedTerrainSurface borrowed(&chopper->terrain);auto* surface=borrowed.Get();
    const float radius=std::hypot(after[0]-before[0],after[1]-before[1])*.5f;
    terrainSurfaceUpdate(surface,middle,radius,nullptr);
    struct Query {
        const TerrainTopology* topology;const float *before,*after,*minimum,*maximum;
        float closest=std::numeric_limits<float>::max();uint32_t ground=UINT32_MAX;
    } query{surface->topology,before,after,minimum,maximum};
    const auto visit=[](const TerrainPolygon* polygon,void* context) {
        auto& q=*static_cast<Query*>(context);
        // Only original SIM ground. Roofs, barriers, opaque render models
        // and a global highest-below search do not define this admission.
        if(!polygon->encoded || (polygon->flags&10u))return true;
        const auto index=polygon->encoded-q.topology->polygons;
        if(index<0 || static_cast<size_t>(index)>=q.topology->importedGroundCount)return true;
        const auto& ground=q.topology->importedGround[index];if(ground.normal[2]==0)return true;
        const auto elevation=[&](const float* p) {return double(ground.corners[0][2])-
            (((double(p[0])-ground.corners[0][0])*ground.normal[0]+(double(p[1])-ground.corners[0][1])*ground.normal[1])/ground.normal[2]);};
        // One-sided ground: passing beneath a bridge or climbing from its
        // underside must never lift the aircraft onto the upper deck.
        if(!(double(q.before[2])>elevation(q.before) && double(q.after[2])<elevation(q.after)))return true;
        if(terrainPolygonTestSegment(polygon,&q.closest,q.before,q.after,q.minimum,q.maximum,true))
            q.ground=static_cast<uint32_t>(index);
        return true;
    };
    if(localPhysical42) {
        // The PC ground-height sampler above deliberately borrows P1's
        // streamed window. Physical crossing is a WORLD query at the
        // aircraft, however: P1 driving away cannot remove this local SIM.
        // Use the same spatially collected, owned polygons and layer, with
        // no P1-compartment or render-visibility filter. No global query
        // contract changes, roof meshes or alternate height sources.
        for(size_t i=0;i<surface->polygonCount;++i) {
            const auto* polygon=surface->polygons[i];
            if(!polygon->encoded)continue;
            const auto index=polygon->encoded-surface->topology->polygons;
            if(index<0 || static_cast<size_t>(index)>=surface->topology->importedGroundCount)continue;
            const auto layer=surface->topology->importedGround[index].flags&15u;
            if(surface->importedGroundLayer && layer && surface->importedGroundLayer!=layer)continue;
            visit(polygon,&query);
        }
    } else terrainSurfaceVisitQueryPolygons(surface,before,minimum,maximum,visit,&query);
    if(query.ground==UINT32_MAX)return 0;
    const auto& ground=surface->topology->importedGround[query.ground];
    const float height=static_cast<float>(double(ground.corners[0][2])-
        (((double(after[0])-ground.corners[0][0])*ground.normal[0]+(double(after[1])-ground.corners[0][1])*ground.normal[1])/ground.normal[2]));
    // Restore the native Chopper Move floor admission that the new PC
    // actuator bypassed: floor/clearance, never an alternative flight path.
    //5.5 is the original PC body clearance already used by ApplyControls.
    chopper->position[2]=height+5.5f;
    if(chopper->verticalVelocity<0.0f)chopper->verticalVelocity=0.0f;
    hp2::Require(terrainSurfaceImportedFlightBindGround(&chopper->terrain,chopper->position,query.ground),
        "Imported helicopter ground crossing lost its actual SIM owner");
    chopper->groundHeight=height;return 1;
}

static void chopperAdmitSourceWorldStep43(Chopper* chopper,const float before[4],float elapsed)
{
    const auto* nav=chopper->environment.navigation;
    const float after[3]{chopper->position[0],chopper->position[1],chopper->position[2]};
    float required=std::numeric_limits<float>::lowest();
    AerialSupportSweep support{};
    // HeliSheet covers landscape, not just driveable SIM. Only the nearest
    // actual surface BELOW this body supplies clearance: never an overhead
    // roof, transparent foliage or an infinite extrapolated landscape plane.
    if(aerialNavigationSourceContactBelow(nav,after,&support))required=support.supportHeight;
    double t{},vertices[9]{},plane[4]{};
    if(aerialNavigationSourceGroundCrossing(nav,before,after,&t,vertices,plane)) {
        float crossingHeight=static_cast<float>(double(before[2])+(double(after[2])-before[2])*t);
        if(plane[2]==0) {
            // Native vertical hold/climb at a real finite cliff face.
            crossingHeight=static_cast<float>(std::max({vertices[2],vertices[5],vertices[8]}));
        }
        required=std::max(required,crossingHeight+5.5f);
    }
    if(!(required>chopper->position[2]))return;
    const float maximumClimb=before[2]+25.0f*elapsed;
    if(required>maximumClimb) {
        // Original PS2 climb speed; hold this attempted XY step until its
        // finite obstacle clears instead of jumping up through the terrain.
        chopper->position[0]=before[0];chopper->position[1]=before[1];
        chopper->position[2]=maximumClimb;chopper->verticalVelocity=25.0f;
    } else {
        chopper->position[2]=required;
        chopper->verticalVelocity=std::max(0.0f,(required-before[2])/elapsed);
    }
}

// Source police_support_x87::set_helicopter_speed/apply_helicopter_controls
// and ai_lifecycle_collision::update_collision_vehicle. PAL continues to
// own phases, pursuit targets and weapon timing. This replaces, rather than
// stacks with, its ground-road steering/edge retries for authored PC flight.
static int32_t chopperMoveSource40(Chopper* chopper,float elapsed)
{
    if(!(elapsed>0.0f) || !std::isfinite(elapsed))return 0;
    const float before[4]{chopper->position[0],chopper->position[1],chopper->position[2],0};
    AerialSourceProjection ahead{};
    const float speed=chopper->horizontalSpeed;
    if(!aerialNavigationSourceFlightLookahead(chopper->environment.navigation,&chopper->sourceAir,
        chopper->position,std::max(std::abs(speed),8.9406f),&ahead)) {
        chopperFailure(chopper,"flight40.sample",WORLD_SERVICES_INVALID_BINDING);return 0;
    }
    float local[2]{ahead.position[0]-chopper->position[0],ahead.position[1]-chopper->position[1]};
    chopperToLocal(chopper,local,local);
    constexpr float sourceRadians=6.2831854820251465f;
    const float angle=local[0]!=0.0f || local[1]!=0.0f ? -std::atan2(local[1],local[0])/sourceRadians : 0.0f;
    const float steeringAngle=speed<0.0f?-angle:angle;
    const int steeringByte=static_cast<int>(std::clamp(60.0f*steeringAngle,-0.5f,0.5f)*254.0f);
    float steering=static_cast<float>(steeringByte)*0.0078740157186985015869140625f;
    if(speed<0.0f)steering=-steering;

    float desired=chopper->sourceDesiredSpeed40;
    const double difference=1.0-std::cos(double(steeringAngle)*sourceRadians);
    if(difference>double(0.01f)) {
        const float limit=static_cast<float>((double(0.25f)*sourceRadians)*(double(5.0f)/difference));
        desired=std::clamp(desired,-limit,limit);
    }
    // The PC runs these discrete controls at60Hz. Scale their response by
    // simulation time when a caller supplies a different step; presentation
    // frames never advance the controls. At1/60 all source operands match.
    const float ticks=elapsed*60.0f;
    float& throttle=chopper->sourceThrottle40;
    if(speed<desired)throttle=std::min(1.0f,throttle+0.06f*ticks);
    else if(desired<speed)throttle=std::max(-1.0f,throttle-0.06f*ticks);
    else if(throttle<0.0f)throttle=std::min(0.0f,throttle+0.06f*ticks);
    else if(throttle>0.0f)throttle=std::max(0.0f,throttle-0.06f*ticks);
    const float speedDifference=std::abs(speed-desired);
    if(speedDifference<4.4703f) {
        const float bound=speedDifference*0.22369861602783203125f;
        const float limited=std::clamp(throttle,-bound,bound);
        const float retained=std::pow(0.2f,ticks);
        throttle=limited*(1.0f-retained)+throttle*retained;
    }
    const int pedal=static_cast<int>(throttle*255.0f);
    const float damping=1.0f-0.894060075283050537109375f/chopperSourceSpeedLimit40;
    const float decay=std::pow(damping,ticks);
    const float pedalSteps=ticks==1.0f?1.0f:(1.0f-decay)/(1.0f-damping);
    const float next=std::clamp(decay*speed+static_cast<float>(pedal)*0.0035061179660260677337646484375f*pedalSteps,
        -chopperSourceSpeedLimit40,chopperSourceSpeedLimit40);
    chopper->horizontalSpeed=next;chopper->forwardAcceleration=(next-speed)/elapsed;
    chopper->desiredPitch=std::clamp((desired-next)*0.0024855402298271656036376953125f,
        -0.0416666679084300994873046875f,0.0416666679084300994873046875f)*360.0f;
    chopper->desiredRoll=std::clamp(next*steering*-0.0024855402298271656036376953125f,
        -0.0555555559694766998291015625f,0.0555555559694766998291015625f)*360.0f;
    chopper->pitch+=(chopper->desiredPitch-chopper->pitch)*elapsed;
    chopper->roll+=(chopper->desiredRoll-chopper->roll)*elapsed;
    chopper->yawRate=steering*90.0f;
    chopperRotateYaw(chopper,-chopper->yawRate*elapsed);

    chopper->sourceClimbTarget=ahead.position[2]-3.0f;
    float height=chopper->sourceClimbTarget;bool found=false;
    const float ground=chopperSourceElevation42(chopper,&chopper->terrain,chopper->position,nullptr,&found,true);
    // PC helicopters disable the generic rigid-body solver. Its no-floor
    // recovery/hull clamp must NOT be added to this kinematic controller.
    if(found && chopper->position[2]-ground>0.0f)height=std::max(height,ground+5.5f);
    const bool world43=chopper->environment.route->nativePreparedInputVersion>=43u;
    if(world43) {
        AerialSupportSweep support{};
        if(aerialNavigationSourceContactBelow(chopper->environment.navigation,chopper->position,&support))
            height=std::max(height,support.supportHeight);
        // The same authored lookahead anticipates rising landscape. The
        // reference is bounded by the real body/source height, so a roof
        // above an underpass cannot become a global highest-floor command.
        const float future[3]{ahead.position[0],ahead.position[1],std::max(chopper->position[2],ahead.position[2])};
        if(aerialNavigationSourceContactBelow(chopper->environment.navigation,future,&support))
            height=std::max(height,support.supportHeight);
    }
    chopper->verticalVelocity=2.0f*(height-chopper->position[2]);
    float correction[2]{};chopperSourcePathDelta34(chopper,elapsed,correction);
    const float yaw=chopper->yaw*(sourceRadians/360.0f);
    chopper->position[0]+=next*std::cos(yaw)*elapsed+correction[0];
    chopper->position[1]-=next*std::sin(yaw)*elapsed-correction[1];
    chopper->position[2]+=chopper->verticalVelocity*elapsed;
    if(world43)chopperAdmitSourceWorldStep43(chopper,before,elapsed);
    else chopperAdmitSourceGroundStep41(chopper,before);
    chopperRefreshGround(chopper);
    if(!chopperUpdateSourceAir(chopper)) {
        chopperFailure(chopper,"flight40.cursor",WORLD_SERVICES_INVALID_BINDING);return 0;
    }
    trackRouteUpdateLocation(chopper->environment.route,&chopper->routeLocation,chopper->position);
    uint32_t flags=0;chopperNavigationQuery(chopper,chopper->position,nullptr,&flags);
    chopper->downwashEnabled=static_cast<int32_t>((flags^1u)&1u);
    chopperBuildFrame(chopper);return 1;
}

int32_t chopperMove(Chopper* chopper,float elapsed)
{
    int32_t attempts=0;bool heldForAscent=false,sourceRequestedMotion34=false,sourceRequestedXY34=false;
    const float before[3]={chopper->position[0],chopper->position[1],chopper->position[2]};
    if(chopperUsesSourceAir(chopper) &&
        !chopperUpdateSourceAir(chopper)) {
        chopperFailure(chopper,"move.cursor.before",WORLD_SERVICES_INVALID_BINDING);return 0;
    }
    if(chopperUsesSourceControls40(chopper) && chopper->phase!=3 && chopper->phase!=5 && chopper->phase!=6)
        return chopperMoveSource40(chopper,elapsed);
    float sourceDelta[2];const bool sourcePathStep34=chopperSourcePathDelta34(chopper,elapsed,sourceDelta);
    float preparedHeight=std::numeric_limits<float>::quiet_NaN();
    const bool sourceVertical38=chopperUsesSourceHeight38(chopper) && chopper->phase!=3 && chopper->phase!=5 && chopper->phase!=6;
    if(sourceVertical38) {
        AerialSourceProjection ahead{};
        const float lookahead=std::max(std::abs(chopper->horizontalSpeed),8.9406f);
        if(!aerialNavigationSourceFlightLookahead(chopper->environment.navigation,&chopper->sourceAir,
            chopper->position,lookahead,&ahead)) {
            chopperFailure(chopper,"height38.source.lookahead",WORLD_SERVICES_INVALID_BINDING);return 0;
        }
        chopper->sourceClimbTarget=ahead.position[2]-3.0f;
        preparedHeight=chopper->sourceClimbTarget;
        float physical;
        // PC applies the5.5m minimum only for a positive measured distance
        // to the ground. An above-body SIM layer is not an ascent command.
        if(chopperSourceContactMinimum33(chopper,chopper->position,physical) &&
            chopper->position[2]-(physical-5.5f)>0.0f)preparedHeight=std::max(preparedHeight,physical);
        chopper->verticalVelocity=(preparedHeight-chopper->position[2])*2.0f;
    } else if(chopperUsesSourceFlight37(chopper) && chopper->phase!=3 && chopper->phase!=5 && chopper->phase!=6) {
        if(chopperNavigationQuery(chopper,chopper->position,&preparedHeight,nullptr))
            // PC apply_helicopter_controls_retained: source target height
            // owns the vertical response; it never freezes an XY step.
            chopper->verticalVelocity=(preparedHeight-chopper->position[2])*2.0f;
    } else chopperPrepareSourceVertical(chopper,chopper->position,elapsed,&preparedHeight);
    if (chopper->movementMode==1) {
        chopperRotateYaw(chopper,chopper->turnRate*elapsed);
        if(sourcePathStep34) {
            chopper->position[0]+=sourceDelta[0];chopper->position[1]+=sourceDelta[1];
            chopperPrepareSourceVertical(chopper,chopper->position,elapsed,&preparedHeight);
        }
        if(sourceVertical38) {
            chopper->position[2]+=chopper->verticalVelocity*elapsed;
        } else if (!(fabsf(chopper->verticalVelocity)<=0.001f)) {
            chopper->position[2]+=chopper->verticalVelocity*elapsed;
            if (chopper->verticalVelocity<0.0f) {
                float height;
                const bool found=std::isfinite(preparedHeight) ? (height=preparedHeight,true) :
                    chopperNavigationQuery(chopper,chopper->position,&height,NULL)!=0;
                if (found &&
                        chopper->position[2]<height) {
                    chopper->position[2]=height;chopper->verticalVelocity=0;
                }
            } else if(std::isfinite(preparedHeight)) {
                if(chopper->position[2]>=preparedHeight){chopper->position[2]=preparedHeight;chopper->verticalVelocity=0;}
            } else if(chopperUsesSourceAir(chopper))chopperClampSourceCruiseAscent(chopper,chopper->position);
        }
    } else {
        const float acceleration=elapsed*chopper->forwardAcceleration;
        const float yawStep=elapsed*chopper->yawRate;
        chopper->horizontalSpeed+=acceleration;
        if (chopper->horizontalSpeed<0.0f) chopper->horizontalSpeed=0.0f;
        else if (chopper->horizontalSpeed>100.0f) chopper->horizontalSpeed=100.0f;
        chopper->desiredPitch=chopper->horizontalSpeed*0.15f;
        if (chopper->desiredPitch>20.0f) chopper->desiredPitch=20.0f;
        if (!(fabsf(yawStep)<=0.001f) && chopper->horizontalSpeed>1.0f) {
            float angle=(float)vectorAtan2Angle(chopper->horizontalSpeed,yawStep)*0.0054931640625f;
            if (angle>=180.0f) angle-=360.0f;
            chopperRotateYaw(chopper,angle*elapsed);
        }
        float relative[2]={chopper->current.pose->position[0]-chopper->position[0],
                           chopper->current.pose->position[1]-chopper->position[1]};
        chopperToLocal(chopper,relative,relative);
        const int32_t turnRight=relative[1]>0.0f;
        float point[2],delta[2],height;uint32_t flags;
        for (;;) {
            const float velocity[2]={chopper->horizontalSpeed,0};
            chopperRotate2(delta,velocity,chopper->yaw);
            delta[0]*=elapsed;delta[1]*=elapsed;
            if(sourcePathStep34){delta[0]+=sourceDelta[0];delta[1]+=sourceDelta[1];}
            point[0]=chopper->position[0]+delta[0];point[1]=chopper->position[1]+delta[1];
            if (chopperNavigationQuery(chopper,point,&height,&flags)) break;
            if (++attempts==4) {
                point[0]=chopper->position[0];point[1]=chopper->position[1];
                height=chopper->position[2];flags=0;break;
            }
            chopper->planningCooldown=0;chopperRotateYaw(chopper,turnRight ? 5.0f : -5.0f);
        }
        chopper->position[0]=point[0];chopper->position[1]=point[1];
        chopperPrepareSourceVertical(chopper,point,elapsed,&height);
        if(sourceVertical38) {
            chopper->position[2]+=chopper->verticalVelocity*elapsed;
        } else if (!(fabsf(chopper->verticalVelocity)<=0.001f)) {
            chopper->position[2]+=chopper->verticalVelocity*elapsed;
            if (chopper->verticalVelocity<0.0f && chopper->position[2]<height) {
                chopper->position[2]=height;chopper->verticalVelocity=0;
            } else if(chopper->verticalVelocity>0.0f) {
                if(chopperUsesFlightSupport28(chopper)) {
                    if(chopper->position[2]>=height){chopper->position[2]=height;chopper->verticalVelocity=0;}
                } else if(chopperUsesSourceAir(chopper))chopperClampSourceCruiseAscent(chopper,point);
            }
        } else if(!(chopperUsesSourceTarget34(chopper) && chopper->phase==5))chopper->position[2]=height;
        if(chopperUsesSourceTarget34(chopper)) {
            sourceRequestedXY34=chopper->position[0]!=before[0] || chopper->position[1]!=before[1];
            sourceRequestedMotion34=sourceRequestedXY34 || chopper->position[2]!=before[2];
        }
        heldForAscent=chopperConstrainSourceStep(chopper,before,elapsed);
        delta[0]=chopper->position[0]-before[0];delta[1]=chopper->position[1]-before[1];
        chopper->downwashEnabled=(int32_t)((flags^1u)&1u);
        if(!chopperUsesSourceGround39(chopper))terrainSurfaceUpdate(&chopper->terrain,chopper->position,1.0f,delta);
        chopperRefreshGround(chopper);
        trackRouteUpdateLocation(chopper->environment.route,&chopper->routeLocation,chopper->position);
    }
    if(chopperUsesSourceTarget34(chopper) && chopper->movementMode==1) {
        sourceRequestedXY34=chopper->position[0]!=before[0] || chopper->position[1]!=before[1];
        sourceRequestedMotion34=sourceRequestedXY34 || chopper->position[2]!=before[2];
    }
    if(chopperUsesSourceTarget33(chopper) && chopper->movementMode==1)
        heldForAscent=chopperConstrainSourceStep(chopper,before,elapsed);
    if(sourcePathStep34 && chopper->movementMode==1) {
        const float delta[2]{chopper->position[0]-before[0],chopper->position[1]-before[1]};
        if(!chopperUsesSourceGround39(chopper))terrainSurfaceUpdate(&chopper->terrain,chopper->position,1.0f,delta);
        chopperRefreshGround(chopper);
        trackRouteUpdateLocation(chopper->environment.route,&chopper->routeLocation,chopper->position);
    }
    if(chopperUsesSourceAir(chopper) && !chopperUsesSourceTarget33(chopper) && !chopperUsesSourceOwner35(chopper)) {
        float support;
        // The physical/opaque minimum is never rate-limited with the cruise
        // profile. A rising roof/floor remains an immediate safety constraint.
        const auto physical=chopperUsesFlightSupport28(chopper) ?
            aerialNavigationSourcePhysicalQuery(chopper->environment.navigation,chopper->position,&support,nullptr) :
            aerialNavigationQuery(chopper->environment.navigation,chopper->position,&support,nullptr);
        if(physical &&
            chopper->position[2]<support) {
            chopper->position[2]=support;if(chopper->verticalVelocity<0.0f)chopper->verticalVelocity=0.0f;
        }
    }
    if(chopperUsesSourceAir(chopper) &&
        !chopperUpdateSourceAir(chopper)) {
        chopperFailure(chopper,"move.cursor.after",WORLD_SERVICES_INVALID_BINDING);return 0;
    }
    chopperApproach(chopper->desiredPitch,&chopper->pitch,elapsed*20.0f);
    chopperApproach(chopper->desiredRoll,&chopper->roll,elapsed*20.0f);
    chopperBuildFrame(chopper);
    // Only a requested physical step with NONE admitted is blocked. A
    // native stationary hover/drop/turn is not a collision failure.
    if(chopperUsesSourceTarget34(chopper)) {
        const bool horizontalHeld=sourceRequestedXY34 && chopper->position[0]==before[0] && chopper->position[1]==before[1];
        // A real still-active native25m/s climb can legitimately wait for
        // route clearance. Reaching/clamping its height (VZ0), however,
        // cannot let sub-millimetre target jitter erase a blocked XY step
        // forever. Keep the original.5s obstacle/Exit owner, with no epsilon.
        const bool climbing=chopper->verticalVelocity>0.0f && chopper->position[2]>before[2];
        if(horizontalHeld && !climbing)return 0;
        if(sourceRequestedMotion34 && chopper->position[0]==before[0] &&
            chopper->position[1]==before[1] && chopper->position[2]==before[2])return 0;
    }
    return attempts!=4 || heldForAscent;
}
