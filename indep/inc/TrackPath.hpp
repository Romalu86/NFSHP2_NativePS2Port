#ifndef NFSHP2_TRACK_PATH_HPP
#define NFSHP2_TRACK_PATH_HPP

#include "indep/inc/QuickSpline.hpp"

#ifdef __cplusplus
extern "C" {
#endif

/* Native route topology decoded from the authored route section/node chunks.
 * These records are not console layouts. Nodes use XY; route elevation and
 * collision elevation belong to TerrainSurface. All referenced indices must
 * be in range, sections contain at least two nodes, and splines are finite. */
typedef struct TrackRouteNode {
    float point[2];
    int8_t section;
    uint8_t flags;
    int16_t neighbors[3];
    float distance;
} TrackRouteNode;

typedef struct TrackRouteSection {
    uint8_t flags;
    int8_t closed;
    int16_t firstNode;
    int16_t endNode;
    int16_t nodeCount;
    float startDistance;
    float nominalLength;
    float distanceScale;
    float endpoints[4];
    QuickSpline* curve;
} TrackRouteSection;

/* Versioned PC-road import data. These are source continuous-road samples,
 * not extra PS2 lanes or fields hidden in the original section records. */
typedef struct TrackRouteSourceNode {
    float elevation;
    float leftWidth;
    float rightWidth;
    float preferredAcross;
    float targetSpeed;
} TrackRouteSourceNode;

/* Original level.dat kind20 Drive Path, independently owned from AIP. */
typedef struct TrackSourceDrivePoint {
    float position[3];
    float cumulativeDistance;
} TrackSourceDrivePoint;

/* PC insert_path_section owns endpoint identity, not the generated PS2
 * traffic banks. Its eight incident sections retain authored insertion order. */
typedef struct TrackSourceEndpoint {
    float point[3];
    int32_t count;
    int32_t sections[8];
} TrackSourceEndpoint;

typedef struct TrackRoute {
    float length;
    int32_t reverse;
    int32_t sectionCount;
    TrackRouteSection* sections;
    int32_t nodeCount;
    TrackRouteNode* nodes;
    /* Zero/null for every original track. PCR1 is an explicit PC content
     * adapter, owned by the same TrackRouteData as the native node arrays. */
    uint32_t sourceRoadFlags;
    /* PCR1 v2 stores disjoint traffic banks explicitly. Zero for PAL and
     * PCR1 v1 resources; these fields never change original wire records. */
    int32_t sourceTrafficFirst;
    int32_t sourceTrafficCount;
    const TrackRouteSourceNode* sourceRoadNodes;
    const uint32_t* sourceSectionUseCounts;
    int32_t sourceDrivePointCount;
    const TrackSourceDrivePoint* sourceDrivePoints;
    float sourceDriveOpenLength;
    float sourceDriveCyclicLength;
    int32_t sourceDriveCircuit;
    int32_t sourceReflectLegacyY;
    int32_t sourceEndpointCount;
    const TrackSourceEndpoint* sourceEndpoints;
    const int32_t* sourceSectionEndpoints; /* two indices per raw section */
    const float* sourceNodeArc;
    /* Replay24 selects this resource-prepared native road view. Raw PCR
     * remains immutable; native controllers consume recovery groups. */
    int32_t nativePreparedPaths;
    int32_t nativeTrafficFirst[2]; /* opposing, forward; actual native groups */
    int32_t nativeTrafficCount;
    /* Immutable host input-policy version; zero for original resources. */
    uint32_t nativePreparedInputVersion;
} TrackRoute;

struct DriverSourceRoadSample;
struct DriverSourcePathView;
struct ReplaySnapshot;
typedef struct TrackSourcePathFrame {
    int32_t section;
    int32_t node;
    int32_t direction;
} TrackSourcePathFrame;
struct TrackSourcePathState;
typedef int32_t (*TrackSourcePathChoose)(void* context,
    const struct TrackSourcePathState* path,const int32_t* sections,int32_t count,int32_t endpoint);
typedef struct TrackSourcePathState {
    const TrackRoute* route;
    TrackSourcePathFrame previous,current,next;
    TrackSourcePathChoose choose;
    void* chooseContext;
} TrackSourcePathState;

void trackSourcePathInitialize(TrackSourcePathState* path,const TrackRoute* route,
    TrackSourcePathChoose choose,void* context);
int32_t trackSourcePathBind(TrackSourcePathState* path,int32_t section,int32_t node,int32_t direction);
int32_t trackSourcePathRefresh(TrackSourcePathState* path,const float position[3],
    const float heading[3],int32_t forcedDirection);
int32_t trackSourcePathUpdateSample(TrackSourcePathState* path,const float position[3]);
int32_t trackSourcePathLocate(const TrackSourcePathState* path,int32_t offset,TrackSourcePathFrame* frame);
int32_t trackSourcePathSample(const void* path,int32_t offset,struct DriverSourceRoadSample* sample);
int32_t trackSourcePathView(const TrackSourcePathState* path,struct DriverSourcePathView* view);
int32_t trackSourcePathTarget(TrackSourcePathState* path,const float position[3],float distance,
    struct DriverSourceRoadSample* sample);
void trackSourcePathReverse(TrackSourcePathState* path);
int32_t trackSourcePathTrafficChoose(void* context,const TrackSourcePathState* path,
    const int32_t* sections,int32_t count,int32_t endpoint);
int32_t trackSourcePathLeastChoose(void* context,const TrackSourcePathState* path,
    const int32_t* sections,int32_t count,int32_t endpoint);
void trackSourcePathSnapshot(TrackSourcePathState* path,struct ReplaySnapshot* snapshot);
/* The source heading branch cut is atan2(PC physical X,PC physical Z). */
float trackSourcePathHeading(const TrackRoute* route,const float nativeForward[3]);

/* PCR1 v2/flag16 owns explicit banks after every authored ground section.
 * Version1/flag8 keeps50/70 and twenty groups; PAL keeps50/60 and ten. */
int32_t trackRouteTrafficGroupFirst(const TrackRoute* route,int32_t forward);
int32_t trackRouteTrafficGroupCount(const TrackRoute* route);
int32_t trackRouteTrafficGroupForward(const TrackRoute* route,int32_t groupId);

/* PC nearest_track_point uses horizontal distance, independently of the
 * branched AIP recovery graph. Returns -1 when the owner is not present. */
int32_t trackSourceDriveNearestPoint(const TrackRoute* route,const float point[2]);
int32_t trackSourceDrivePointAhead(const TrackRoute* route,const float origin[2],
    const float target[2],int32_t forward);

typedef struct TrackRouteLocation {
    float point[2];
    const TrackRouteNode* node;
    float parameter;
    float progress;
    float distance;
    float direction[2];
} TrackRouteLocation;
struct ReplaySnapshot;
void trackRouteLocationSnapshot(const TrackRoute* route,TrackRouteLocation* location,
    struct ReplaySnapshot* snapshot);

// Signed shortest difference on a periodic coordinate. The caller supplies
// the period used by the game state. A result can still be outside the half
// interval when the two inputs are more than one whole turn apart.
float trackWrappedDelta(float period, float position, float reference);

// Fixed-period variants used by the original simulation.
float trackWrappedDelta100(float position, float reference);
float trackWrappedDeltaUnit(float position, float reference);


/* Created curves are owned by the route. An existing non-null section curve
 * is retained unchanged and must use the same native allocation contract if
 * trackRouteDispose is called. Topology arrays themselves remain borrowed. */
int32_t trackRouteBuildCurves(TrackRoute* route);
void trackRouteDispose(TrackRoute* route);
const TrackRouteNode* trackRouteFindNearestNode(const TrackRoute* route, const float point[2]);
const TrackRouteNode* trackRouteFindNodeNearDistance(const TrackRoute* route, const float point[2], float distance);
const TrackRouteNode* trackRouteFindLocalNode(const TrackRoute* route, const float point[2], const TrackRouteNode* node);
void trackRouteUpdateLocation(const TrackRoute* route, TrackRouteLocation* location, const float point[2]);
void trackRouteUpdateGroundLocation(const TrackRoute* route,TrackRouteLocation* location,const float point[3]);
struct CarRecoveryPointRegistry;
struct CarRecoveryGroup;
struct CarRecoveryPose;
struct TerrainSurface;
/* Imported road ownership uses the finite authored road surface rather than
 * distance to its centre line. The physical ground is borrowed read-only. */
int32_t trackSourceGroundRoad(const TrackRoute* route,
    const struct CarRecoveryPointRegistry* registry,const float point[3],
    struct TerrainSurface* terrain,const struct CarRecoveryGroup** group,
    const struct CarRecoveryPose** pose);
/* Exact original PC containing quad around an already owned ground sample.
 * Native coincident decision records do not add source road area. */
int32_t trackSourceRoadContains(const TrackRoute* route,const struct CarRecoveryPointRegistry* registry,
    const struct CarRecoveryGroup* group,const struct CarRecoveryPose* pose,const float point[3]);
/* Imported live cars borrow their actual controller's existing current road.
 * Inside its authored corridor, retain that source section before nearest
 * recovery. No extra route state or snapshot fields are introduced. */
void trackRouteUpdateGroundLocationOnRoad(const TrackRoute* route,TrackRouteLocation* location,
    const float point[3],const struct CarRecoveryPointRegistry* registry,
    const struct CarRecoveryGroup* group,const struct CarRecoveryPose* pose);
/* Convenience accessor to the shared trackWrappedDelta implementation. */
float trackRouteDistanceDifference(const TrackRoute* route, float first, float second);
TrackRouteLocation* trackRouteLocationInitialize(TrackRouteLocation* location);
TrackRouteLocation* trackRouteLocationAtPoint(const TrackRoute* route, TrackRouteLocation* location, const float point[2]);
void trackRouteRelocate(const TrackRoute* route, TrackRouteLocation* location, const float point[2], float distance);

/* Full PAL208350/208820 distance overloads. The zero result is a native
 * invalid-input/undefined-console-scratch failure, never a successful position.
 * Failure leaves the caller's coordinate unchanged; a finite positive route,
 * live spline and nonzero segment tangent are required for publication. */
int32_t trackRoutePositionAtDistance(const TrackRoute* route,TrackRouteLocation* location,
    float distance,float across,int32_t sectionIndex);
int32_t trackCoordinatePositionAtDistance(const TrackRoute* route,TrackRouteLocation* location,
    float distance,float across);

#ifdef __cplusplus
}

#include <cstdint>
#include <vector>
#include "indep/inc/Track.hpp"

namespace hp2 {

class TrackRouteData final {
public:
    explicit TrackRouteData(const std::vector<std::uint8_t>& track, bool reverse = false,
        const NativeTrackWorldFrame& frame={});
    ~TrackRouteData();
    TrackRouteData(const TrackRouteData&) = delete;
    TrackRouteData& operator=(const TrackRouteData&) = delete;
    TrackRouteData(TrackRouteData&&) = delete;
    TrackRouteData& operator=(TrackRouteData&&) = delete;
    TrackRoute& Native() noexcept { return route_; }
    const TrackRoute& Native() const noexcept { return route_; }

private:
    TrackRoute route_{};
    std::vector<TrackRouteSection> sections_;
    std::vector<TrackRouteNode> nodes_;
    std::vector<TrackRouteSourceNode> sourceNodes_;
    std::vector<std::uint32_t> sourceSectionUseCounts_;
    std::vector<TrackSourceDrivePoint> sourceDrivePoints_;
    std::vector<TrackSourceEndpoint> sourceEndpoints_;
    std::vector<int32_t> sourceSectionEndpoints_;
    std::vector<float> sourceNodeArc_;
};

} // namespace hp2

#endif
#endif
