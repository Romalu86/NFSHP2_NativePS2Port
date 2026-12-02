#ifndef NFSHP2_TRAFFICDRIVER_HPP
#define NFSHP2_TRAFFICDRIVER_HPP

// Native declarations use the PC runtime layout.

#include "indep/inc/CarDriver.hpp"
#include "indep/inc/TrackRoute.hpp"
#include "indep/inc/AICarController.hpp"
#include "indep/inc/PsychoDriver.hpp"
#include "indep/inc/TrackPath.hpp"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct TrafficSourceState {
    TrackSourcePathState path;
    float tickRemainder;
    float pedal;
    float steering;
    float wantedSpeed;
    float target[3];
    float inactiveSince;
    float lastPosition[3];
    int32_t active;
    int32_t direction;
    int32_t airborneTicks;
    int32_t recovery;
    int32_t selectedLane;
    int32_t sourceTicks;
} TrafficSourceState;

struct TrafficDriver {
    DriverAIBase base;
    AIControls input;
    int32_t roadBranch;
    CarDriverResult result;
    /* Native22 explicitly owns the source PC controller; <=21 replays keep
     * the original generated-bank controller and its route identity. */
    int32_t sourcePolicy;
    TrafficSourceState source;
};

CarDriverResult trafficDriverInitialize(TrafficDriver* driver,CarMovement* movement,
    const DriverPhysicsVehicle* physics,DriverAIEnvironment* environment,
    const GameTime* clock,struct CarSoundState* sound);
void trafficDriverDispose(TrafficDriver* driver);
void trafficDriverResetAfterPlacement(TrafficDriver* driver);
/* PC-only V4 authoring uses the existing snapshotted road/goal selector. */
int32_t trafficDriverAuthoredRoadSelector(const DriverAIBase* driver,const DriverAIRoadState* road);
void trafficDriverSetAuthoredRoadSelector(TrafficDriver* driver,int32_t selector);
void trafficDriverApplyAction(TrafficDriver* driver);
void trafficDriverActionTarget(TrafficDriver* driver,float* speed,float* duration,float* tolerance);

const CarRecoveryGroup* trafficDriverCurrentGroup(TrafficDriver* driver, int32_t refreshIfMissing);
const CarRecoveryPose* trafficDriverCurrentPose(TrafficDriver* driver, int32_t refreshIfMissing);
CarDriverResult trafficDriverGetResult(const TrafficDriver* driver);
void trafficDriverThink(TrafficDriver* driver, float elapsed);
void trafficDriverSnapshot(TrafficDriver* driver,struct ReplaySnapshot* snapshot);
void trafficDriverUpdateControls(TrafficDriver* driver, float elapsed);
int32_t trafficDriverHornActive(const TrafficDriver* driver);
CarDriverResult trafficDriverSetHorn(TrafficDriver* driver, int32_t enabled);

#ifdef __cplusplus
}
#endif
#ifdef __cplusplus
extern "C" {
#endif
void trafficDriverGetRouteNumbersToUse(const TrafficDriver* driver,int32_t* first,int32_t* last);
void trafficDriverSetDirection(TrafficDriver* driver,int32_t roadBranch);
int32_t trafficDriverUsesSource(const TrafficDriver* driver);
/* Native58 keeps the PC path/spawn owner while the ordinary PS2 action and
 * AIControls owners supply traffic behaviour. Older recordings retain the
 * complete source controller that produced them. */
int32_t trafficDriverSourceNavigation58(const TrafficDriver* driver);
int32_t trafficDriverSourceRefreshRoad(TrafficDriver* driver);
int32_t trafficDriverSourceNavigationSample(const TrafficDriver* driver,
    int32_t offset,int32_t selector,float point[3]);
void trafficDriverSourceDeactivate(TrafficDriver* driver);
int32_t trafficDriverSourcePlace(TrafficDriver* driver,const TrackSourcePathState* path,
    const float position[3],int32_t direction);
/* Resolve a source traffic half against its finite physical carriageway.
 * The borrowed surface retains the caller's loaded compartment/layer owner.
 * Returns1 for a paved span,0 for existing unpaved behavior,−1 for unresolved
 * floor/window ownership; a scheduler must reject an unresolved placement. */
int32_t trafficDriverSourceRoadTarget(const TrafficDriver* driver,
    const struct TerrainSurface* surface,const struct DriverSourceRoadSample* sample,
    int32_t direction,const float wanted[3],float target[3]);
#ifdef __cplusplus
}
#endif
#endif
