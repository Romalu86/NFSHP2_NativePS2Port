#include "indep/inc/TrackRoute.hpp"
#include "indep/inc/AICarController.hpp"
#include "indep/inc/CameraMover.hpp"
#include "bware/inc/bMath.hpp"
#include "indep/inc/TrackPath.hpp"

#include "indep/inc/Replay.hpp"
#include "bware/inc/bWare.hpp"

#include "bware/inc/bChunk.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>

#include <math.h>
#include <stdlib.h>
#include <string.h>

namespace {
const CarRecoveryGroup* snapshotGroupById(const CarRecoveryPointRegistry* registry,int32_t id)
{
    if(id<0)return nullptr;
    for(size_t i=0;i<registry->groupCount;++i)
        if(registry->groups[i].id==id)return &registry->groups[i];
    hp2::Require(false,"Replay route id is absent from the actual loaded road owner");
    return nullptr;
}
int32_t snapshotPoseIndex(const CarRecoveryGroup* group,const CarRecoveryPose* pose)
{
    if(!group || !pose)return -1;
    for(int32_t i=0;i<group->poseCount;++i)if(&group->poses[i]==pose)return i;
    hp2::Require(false,"Replay road pose is not owned by its authored route");
    return -1;
}
bool snapshotGroundView(const CarRecoveryGroup* group,ReplaySnapshot* snapshot)
{
    if(group && group->nativePreparedPaths && (snapshot->wireFormat!=REPLAY_SNAPSHOT_NATIVE || snapshot->nativeStateVersion<24u)) {
        snapshot->result=REPLAY_SNAPSHOT_NONCANONICAL_EXTENSION;return false;
    }
    if(group && group->sourceDenseGround && (snapshot->wireFormat!=REPLAY_SNAPSHOT_NATIVE || snapshot->nativeStateVersion<23u)){
        snapshot->result=REPLAY_SNAPSHOT_NONCANONICAL_EXTENSION;return false;
    }
    return true;
}
}

// PAL1C2B30..1C2BC4. The serialized route id is signed one-byte data,
// regardless of host pointer size or the resource owner's array order.
void carRecoverySnapshotGroup(const CarRecoveryPointRegistry* registry,
    ReplaySnapshot* snapshot,const CarRecoveryGroup** group)
{
    int32_t id=-1;
    if(!snapshot->restoring && !snapshotGroundView(*group,snapshot))return;
    if(!snapshot->restoring && *group)id=(*group)->id;
    const bool explicitBanks=registry && registry->route && (registry->route->sourceRoadFlags&16u);
    if(explicitBanks && (snapshot->wireFormat!=REPLAY_SNAPSHOT_NATIVE || snapshot->nativeStateVersion<19u)) {
        snapshot->result=REPLAY_SNAPSHOT_NONCANONICAL_EXTENSION;
        return;
    }
    replaySnapshotMoveInteger(snapshot,&id,explicitBanks?2:1);
    if(snapshot->restoring){*group=snapshotGroupById(registry,id);(void)snapshotGroundView(*group,snapshot);}
}

// PAL1C2BC8..1C2C9C. This overload stores an index in a known actual route.
void carRecoverySnapshotPoseInGroup(const CarRecoveryGroup* group,
    ReplaySnapshot* snapshot,const CarRecoveryPose** pose)
{
    if(!snapshotGroundView(group,snapshot))return;
    // The enclosing snapshot has already imported its route. During restore
    // *pose still belongs to the previous live route until MoveInteger below
    // imports the saved index (PAL1C2C20). PAL's temporary pointer difference
    // is overwritten by ReadData; validating that obsolete pair on a native
    // host incorrectly rejects legitimate transitions between authored roads.
    // Capture/checksum modes still validate the live pair, and restore still
    // checks the incoming index against the newly imported retained owner.
    int32_t index=snapshot->restoring?-1:snapshotPoseIndex(group,*pose);
    replaySnapshotMoveInteger(snapshot,&index,2);
    if((snapshot->recording || snapshot->restoring) && *pose && index==-1)*pose=nullptr;
    if(snapshot->restoring) {
        hp2::Require(index<0 || (group && index<group->poseCount),
            "Replay road pose index exceeds the retained route");
        *pose=index<0?nullptr:&group->poses[index];
    }
}

// PAL1C2CA0..1C2D98. The global form packs authored route and pose indices.
void carRecoverySnapshotPose(const CarRecoveryPointRegistry* registry,
    ReplaySnapshot* snapshot,const CarRecoveryPose** pose)
{
    int32_t encoded=-1;
    if(!snapshot->restoring && *pose) {
        const auto* group=snapshotGroupById(registry,(*pose)->groupId);
        if(!snapshotGroundView(group,snapshot))return;
        const auto index=snapshotPoseIndex(group,*pose);
        hp2::Require(group && index>=0 && index<65536,"Replay road reference is invalid");
        const uint32_t bits=(static_cast<uint32_t>(static_cast<uint16_t>(group->id))<<16)|
            static_cast<uint32_t>(index);
        memcpy(&encoded,&bits,sizeof(encoded));
    }
    replaySnapshotMoveInteger(snapshot,&encoded,4);
    if(snapshot->restoring) {
        if(encoded==-1){*pose=nullptr;return;}
        const int32_t groupId=static_cast<int16_t>(static_cast<uint32_t>(encoded)>>16);
        const auto* group=snapshotGroupById(registry,groupId);
        if(!snapshotGroundView(group,snapshot))return;
        const int32_t index=static_cast<uint16_t>(encoded);
        hp2::Require(group && index<group->poseCount,"Replay packed road pose is out of bounds");
        *pose=&group->poses[index];
    }
}

int32_t carRecoveryGroupContainsRouteDistance(const CarRecoveryGroup* group, float distance)
{
    const int32_t afterMinimum = group->minimumRouteDistance <= distance;
    const int32_t beforeMaximum = distance <= group->maximumRouteDistance;
    if (group->minimumRouteDistance < group->maximumRouteDistance)
        return afterMinimum && beforeMaximum;
    return afterMinimum || beforeMaximum;
}

static void copyPosePrefix(CarRecoveryPose* destination, const CarRecoveryPose* source)
{
    memcpy(destination->position, source->position, sizeof(destination->position));
    memcpy(destination->direction, source->direction, sizeof(destination->direction));
    destination->segmentLength = source->segmentLength;
    memcpy(destination->halfWidths, source->halfWidths, sizeof(destination->halfWidths));
    destination->gradeAcross = source->gradeAcross;
    destination->gradeAlong = source->gradeAlong;
    destination->routeDistance = source->routeDistance;
    destination->flags = source->flags;
}

void carRecoverySwapPosePrefix(CarRecoveryPose* first, CarRecoveryPose* second)
{
    if (first == second) return;
    const CarRecoveryPose temporary = *first;
    copyPosePrefix(first, second);
    copyPosePrefix(second, &temporary);
}

// Native owner validation before reproducing the PAL neighbor calculation.
// Subtracting a stale pose pointer from another route's array is undefined C++
// behavior and previously admitted a negative index into the reverse path.
// Use integer addresses only to establish membership; the valid-route index
// and neighbor arithmetic below are otherwise unchanged.
int32_t carRecoveryOwnedPoseIndex(const CarRecoveryGroup* group,
                                       const CarRecoveryPose* pose)
{
    if (!group || !pose || !group->poses || group->poseCount <= 0) return -1;
    const std::uintptr_t base = reinterpret_cast<std::uintptr_t>(group->poses);
    const std::uintptr_t address = reinterpret_cast<std::uintptr_t>(pose);
    if (address < base) return -1;
    const std::uintptr_t distance = address - base;
    const std::uintptr_t stride = sizeof(CarRecoveryPose);
    if (distance % stride != 0 || distance / stride >= static_cast<std::uintptr_t>(group->poseCount))
        return -1;
    return static_cast<int32_t>(distance / stride);
}

const CarRecoveryPose* carRecoverySourceAnchor(const CarRecoveryPointRegistry* registry,
    int32_t groupId,int32_t sourceNode)
{
    const auto* route=registry?registry->route:nullptr;
    if(!route || !(route->sourceRoadFlags&2u) || !route->sourceRoadNodes ||
       groupId<0 || groupId>=route->sectionCount || sourceNode<0 ||
       sourceNode>=route->sections[groupId].nodeCount)return nullptr;
    const int32_t node=route->sections[groupId].firstNode+sourceNode;
    return registry->sourceAnchors && static_cast<size_t>(node)<registry->sourceAnchorCount?registry->sourceAnchors[node]:nullptr;
}

// PAL uses an 8-bit link index in AI connection choices. Verify that a
// retained pointer is a member of this exact table before computing its
// source index; cross-array subtraction is undefined in native C++.
int32_t carRecoveryOwnedConnectionIndex(const CarRecoveryPointRegistry* registry,
                                        const CarRecoveryConnection* connection)
{
    if (!registry || !connection || !registry->connections ||
        !registry->connectionCount || registry->connectionCount > 255u) return -1;
    const uintptr_t base = reinterpret_cast<uintptr_t>(registry->connections);
    const uintptr_t address = reinterpret_cast<uintptr_t>(connection);
    if (address < base) return -1;
    const uintptr_t distance = address - base;
    if (distance % sizeof(CarRecoveryConnection)) return -1;
    const uintptr_t index = distance / sizeof(CarRecoveryConnection);
    return index < registry->connectionCount ? static_cast<int32_t>(index) : -1;
}

const CarRecoveryPose* carRecoveryAdjacentPose(const CarRecoveryGroup* group,
                                              const CarRecoveryPose* pose, int32_t forward)
{
    const int32_t index = carRecoveryOwnedPoseIndex(group, pose);
    if (index < 0) return NULL;
    if (forward) return index + 1 < group->poseCount ? &group->poses[index + 1] : NULL;
    return index ? &group->poses[index - 1] : NULL;
}

const CarRecoveryPose* carRecoveryFirstFollowingPose(const CarRecoveryGroup* group,const float point[2],
                                                     const CarRecoveryPose* first)
{
    if (!point) return NULL;
    const int32_t firstIndex = carRecoveryOwnedPoseIndex(group, first);
    if (firstIndex < 0) return NULL;
    int32_t index=firstIndex;
    const CarRecoveryPose* pose=first;
    for (;;) {
        ++index;
        const float x=point[0]-pose->position[0],y=point[1]-pose->position[1];
        const float firstProjection=x*pose->direction[0],secondProjection=y*pose->direction[1];
        const float projection=-(firstProjection+secondProjection);
        if (!(projection<0.0f) || !(index<group->poseCount)) break;
        ++pose;
    }
    return index<group->poseCount ? pose : NULL;
}

void carRoadPreviewPointXY(const CarRecoveryPose* pose, float output[2], float along, float across)
{
    const float side[2] = {pose->direction[1], -pose->direction[0]};
    vectorMultiplyAdd2(output, pose->position, side, across);
    vectorMultiplyAdd2(output, output, pose->direction, along);
}

void driverRoadPointPosition(const CarRecoveryPose* pose, float output[4],
                              float along, float across)
{
    const float origin[3] = {pose->position[0], pose->position[1], pose->position[2]};
    const float lateral[3] = {pose->direction[1], -pose->direction[0], pose->gradeAcross};
    const float forward[3] = {pose->direction[0], pose->direction[1], pose->gradeAlong};
    for (int axis = 0; axis < 3; ++axis) {
        const float lateralOffset = lateral[axis] * across;
        const float shiftedOrigin = lateralOffset + origin[axis];
        const float forwardOffset = forward[axis] * along;
        output[axis] = forwardOffset + shiftedOrigin;
    }
    output[3] = 0.0f;
}


void trackRouteEditorSetWidths(CarRecoveryPose* pose,float first,float second)
{
    if(64.0f<first)first=64.0f;
    if(first<1.0f)first=1.0f;
    if(64.0f<second)second=64.0f;
    if(second<1.0f)second=1.0f;
    pose->halfWidths[1]=second;
    pose->halfWidths[0]=first;
}

// Road algorithms and resource ownership.
// Individual TrackRoute/AIUtil PDR+MAP/PAL evidence: road_paths77.json.
// Existing PAL algorithms are retained; only native C++ casts are adapted.
void carRecoveryUpdateRouteRange(CarRecoveryGroup* group, const TrackRoute* route)
{
    float minimum[2] = {route->length, route->length};
    float maximum[2] = {0.0f, 0.0f};
    const float halfLength = route->length * 0.5f;
    int32_t wrapped = 0;
    int32_t region = 0;
    TrackRouteLocation location;
    trackRouteLocationInitialize(&location);
    if(!group->nativePreparedPaths)trackRouteUpdateLocation(route, &location, group->poses[0].position);
    float previous = group->nativePreparedPaths?group->poses[0].routeDistance:location.distance;
    if(group->nativePreparedPaths)minimum[0]=maximum[0]=previous;
    for (int32_t index = 1; index < group->poseCount; ++index) {
        if(!group->nativePreparedPaths)trackRouteUpdateLocation(route, &location, group->poses[index].position);
        const float distance = group->nativePreparedPaths?group->poses[index].routeDistance:location.distance;
        if (halfLength < fabsf(distance - previous)) {
            wrapped = 1;
            region ^= 1;
        }
        previous = distance;
        if (maximum[region] < distance) maximum[region] = distance;
        if (distance < minimum[region]) minimum[region] = distance;
    }
    if (wrapped) {
        group->minimumRouteDistance = maximumFinite(minimum[0], minimum[1]);
        group->maximumRouteDistance = minimumFinite(maximum[0], maximum[1]);
    } else {
        group->minimumRouteDistance = minimum[0];
        group->maximumRouteDistance = maximum[0];
    }
}

static float pointDistance(const CarRecoveryPose* pose, const float point[2])
{
    const float x = pose->position[0] - point[0];
    const float y = pose->position[1] - point[1];
    const float xx = x * x;
    const float yy = y * y;
    return sqrtf(xx + yy);
}

float carRecoveryDistance(const TrackRoute* route, const CarRecoveryPose* pose,
                           const float point[2], float routeDistance)
{
    const float distance = pointDistance(pose, point);
    const float along = fabsf(trackWrappedDelta(route->length, pose->routeDistance, routeDistance)) - 24.0f;
    return maximumFinite(along, distance);
}

const CarRecoveryPose* carRecoveryFindInGroup(const CarRecoveryPointRegistry* registry,
                                             const CarRecoveryGroup* group,
                                             const float point[2], float maximumDistance,
                                             float routeDistance, uint32_t flags)
{
    if (point[0] < group->minimum[0] - maximumDistance ||
        group->maximum[0] + maximumDistance < point[0] ||
        point[1] < group->minimum[1] - maximumDistance ||
        group->maximum[1] + maximumDistance < point[1]) return NULL;
    const CarRecoveryPose* selected = NULL;
    for (int32_t index = 0; index < group->poseCount; ++index) {
        const CarRecoveryPose* pose = &group->poses[index];
        const float planarDistance = flags & 32u ? carRecoveryDistance(registry->route, pose, point, routeDistance) :
                                                  pointDistance(pose, point);
        const bool useElevation=(flags&CAR_RECOVERY_USE_ELEVATION)!=0;
        const float distance=useElevation?std::hypot(planarDistance,pose->position[2]-point[2]):planarDistance;
        const float x = point[0] - pose->position[0];
        const float y = point[1] - pose->position[1];
        const float first = x * pose->direction[0];
        const float second = y * pose->direction[1];
        const float projection = -(first + second);
        if ((!(flags & 1u) || 0.0f < projection) && distance < maximumDistance &&
            (!(flags & 2u) || (pose->flags & (1u << 15))) &&
            (!(flags & 4u) || !(pose->flags & (1u << 14)))) {
            selected = pose;
            maximumDistance = distance;
        }
        const int32_t skip = convertFloatToInt32(distance * 0.0416666679084301f) - 2;
        if (!useElevation && !(registry->route && (registry->route->sourceRoadFlags & 2u)) && 0 < skip) index += skip;
    }
    return selected;
}


void driverRoadReversePose(CarRecoveryPose* pose, float routeLength)
{
    float end[4];
    driverRoadPointPosition(pose, end, pose->segmentLength, 0.0f);
    for (int axis = 0; axis < 3; ++axis) pose->position[axis] = end[axis];
    pose->direction[0] = -pose->direction[0];
    pose->direction[1] = -pose->direction[1];
    pose->gradeAlong = -pose->gradeAlong;
    pose->gradeAcross = -pose->gradeAcross;
    const float firstWidth = pose->halfWidths[0];
    pose->halfWidths[0] = pose->halfWidths[1];
    pose->halfWidths[1] = firstWidth;
    pose->routeDistance = routeLength - pose->routeDistance;
    for (int lane = 0; lane < 10; ++lane) {
        const int16_t offset = pose->laneOffsetsQuantized[lane];
        const uint8_t speed = pose->laneSpeeds[lane];
        pose->laneOffsetsQuantized[lane] = pose->laneOffsetsQuantized[lane + 10];
        pose->laneSpeeds[lane] = pose->laneSpeeds[lane + 10];
        pose->laneOffsetsQuantized[lane + 10] = offset;
        pose->laneSpeeds[lane + 10] = speed;
    }
}


CarDriverResult driverRoadPrepareConnections(CarRecoveryPointRegistry* registry)
{
    if (!registry || !registry->route) return CAR_DRIVER_INVALID_BINDING;
    TrackRouteLocation location;
    trackRouteLocationInitialize(&location);
    for (size_t index = 0; index < registry->connectionCount; ++index) {
        CarRecoveryConnection* connection = &registry->connections[index];
        const CarRecoveryPose* first = carRecoveryConnectionPose(registry, connection);
        if (!first) return CAR_DRIVER_MISSING_ROAD;
        const CarRecoveryConnection* following = carRecoveryPointConnection(registry, first);
        if (!following) return CAR_DRIVER_MISSING_ROAD;
        const CarRecoveryPose* destination = carRecoveryConnectionPose(registry, following);
        if (!destination) return CAR_DRIVER_MISSING_ROAD;
        if(registry->route->nativePreparedPaths)connection->routeDistance=destination->routeDistance;
        else {trackRouteUpdateLocation(registry->route, &location, destination->position);connection->routeDistance = location.distance;}
    }
    return CAR_DRIVER_OK;
}

uint32_t carRecoveryConnectionAtDistance(const CarRecoveryPointRegistry* registry, float distance)
{
    // An empty/retired table contains no authored zero-th connection.
    // Callers report MISSING_ROAD before ever using this neutral cursor.
    if (!registry || !registry->connections || !registry->connectionCount) return 0;
    uint32_t index = 0;
    while (registry->connections[index].routeDistance < distance) {
        ++index;
        if (index == registry->connectionCount) return 0;
    }
    return index;
}

const CarRecoveryGroup* carRecoveryConnectionGroup(const CarRecoveryPointRegistry* registry,
                                                   const CarRecoveryConnection* connection)
{
    if (!registry || !connection || (!registry->groups && registry->groupCount)) return NULL;
    for (size_t index=0;index<registry->groupCount;++index)
        if (registry->groups[index].id==connection->groupId) return &registry->groups[index];
    return NULL;
}

const CarRecoveryPose* carRecoveryConnectionPose(const CarRecoveryPointRegistry* registry,
                                                 const CarRecoveryConnection* connection)
{
    const CarRecoveryGroup* group=carRecoveryConnectionGroup(registry,connection);
    if (!group || connection->poseIndex>=group->poseCount) return NULL;
    return &group->poses[connection->poseIndex];
}

const CarRecoveryConnection* carRecoveryPointConnection(const CarRecoveryPointRegistry* registry,
                                                         const CarRecoveryPose* pose)
{
    if (!registry || !pose || !registry->connections) return NULL;
    const size_t index=pose->flags&255u;
    return index<registry->connectionCount ? &registry->connections[index] : NULL;
}

int32_t carRecoveryConnectionsAvailable(const CarRecoveryPointRegistry* registry)
{
    return registry->connections!=NULL;
}


void carRecoveryReversePoseDistance(CarRecoveryPose* pose, float routeLength)
{
    pose->routeDistance = routeLength - pose->routeDistance;
}

void carRecoveryReverseGroup(CarRecoveryMutableGroup* owner, float routeLength)
{
    CarRecoveryGroup* group = owner->group;
    for (int32_t index = 0; index < group->poseCount / 2; ++index)
        carRecoverySwapPosePrefix(&owner->poses[index], &owner->poses[group->poseCount - index - 1]);
    for (int32_t index = 0; index < group->poseCount; ++index)
        driverRoadReversePose(&owner->poses[index], routeLength);
    for (int32_t lane = 0; lane < 10; ++lane) {
        const uint32_t flags = group->laneFlags[lane];
        group->laneFlags[lane] = group->laneFlags[lane + 10];
        group->laneFlags[lane + 10] = flags;
        for (int32_t property = 0; property < 11; ++property) {
            const uint32_t value = group->laneProperties[lane][property];
            group->laneProperties[lane][property] = group->laneProperties[lane + 10][property];
            group->laneProperties[lane + 10][property] = value;
        }
    }
    group->flags ^= 2u;
}

void carRecoveryReverseGroupDistances(CarRecoveryMutableGroup* owner, float routeLength)
{
    for (int32_t index = 0; index < owner->group->poseCount; ++index)
        carRecoveryReversePoseDistance(&owner->poses[index], routeLength);
}

static CarRecoveryMutableGroup* mutableGroup(CarRecoveryMutableGroup* groups, size_t count, int32_t id)
{
    for (size_t index = 0; index < count; ++index)
        if (groups[index].group->id == id) return &groups[index];
    return NULL;
}

void carRecoveryReverseGroups(CarRecoveryMutableGroup* groups, size_t count, float routeLength)
{
    for (int32_t id = 0; id < 70; ++id) {
        CarRecoveryMutableGroup* owner = mutableGroup(groups, count, id);
        if (!owner) continue;
        if (id >= 50) carRecoveryReverseGroupDistances(owner, routeLength);
        else carRecoveryReverseGroup(owner, routeLength);
    }
}

void carRecoveryReverseConnections(CarRecoveryPointRegistry* registry)
{
    for (size_t index = 0; index < registry->connectionCount; ++index) {
        CarRecoveryConnection* connection = &registry->connections[index];
        if (connection->groupId >= 50) continue;
        const CarRecoveryGroup* group = carRecoveryConnectionGroup(registry, connection);
        connection->poseIndex = (uint16_t)(group->poseCount - connection->poseIndex - 1);
        connection->flags ^= 8u;
    }
}

typedef struct OrderedConnection {
    const CarRecoveryConnection* connection;
    uint32_t previousIndex;
} OrderedConnection;

static float connectionDistanceOrder(const void* first, const void* second)
{
    const OrderedConnection* a = static_cast<const OrderedConnection*>(first);
    const OrderedConnection* b = static_cast<const OrderedConnection*>(second);
    return a->connection->routeDistance - b->connection->routeDistance;
}

int32_t carRecoveryPreprocess(CarRecoveryPointRegistry* registry,
    CarRecoveryMutableGroup* groups, size_t count, int32_t forward)
{
    // Low eight pose-flag bits encode a connection index; 255 is the
    // no-connection sentinel. Reject invalid asset ownership *before* the
    // reverse pass mutates any source-owned route or the 256-byte remap table.
    if (!registry || !registry->route || (count && !groups) ||
        (registry->groupCount && !registry->groups) ||
        (registry->connectionCount && !registry->connections) ||
        registry->connectionCount > 255) return 0;
    for (size_t i=0; i<registry->connectionCount; ++i)
        if (!carRecoveryConnectionPose(registry, &registry->connections[i])) return 0;
    // A remap index absent from the connection table would read an
    // uninitialized stack byte after sort and silently redirect traffic.
    for (size_t g=0; g<registry->groupCount; ++g) {
        const CarRecoveryGroup& group=registry->groups[g];
        if (group.poseCount<0 || (group.poseCount && !group.poses)) return 0;
        for (int32_t i=0; i<group.poseCount; ++i) {
            const uint32_t previous=group.poses[i].flags & 255u;
            if (previous != 255u && previous >= registry->connectionCount) return 0;
        }
    }
    for (size_t g=0; g<count; ++g)
        if (!groups[g].group || (groups[g].group->poseCount && !groups[g].poses)) return 0;
    if (!forward) {
        carRecoveryReverseGroups(groups, count, registry->route->length);
        carRecoveryReverseConnections(registry);
    }
    for (size_t index = 0; index < registry->connectionCount; ++index) {
        const CarRecoveryConnection* connection = &registry->connections[index];
        if ((connection->flags & 7u) == 5u) {
            CarRecoveryMutableGroup* owner = mutableGroup(groups, count, connection->groupId);
            if (!owner) return 0;
            owner->group->flags |= 4u;
        }
    }
    const int32_t groupIdLimit=(registry->route->sourceRoadFlags&16u)?255:100;
    for (int32_t id = 0; id < groupIdLimit; ++id) {
        CarRecoveryMutableGroup* owner = mutableGroup(groups, count, id);
        if (owner) carRecoveryUpdateRouteRange(owner->group, registry->route);
    }
    if (driverRoadPrepareConnections(registry) != CAR_DRIVER_OK) return 0;
    const size_t connectionCount = registry->connectionCount;
    OrderedConnection* ordered = static_cast<OrderedConnection*>(malloc((connectionCount ? connectionCount : 1) * sizeof(*ordered)));
    CarRecoveryConnection* sorted = static_cast<CarRecoveryConnection*>(malloc((connectionCount ? connectionCount : 1) * sizeof(*sorted)));
    if (!ordered || !sorted) { free(ordered); free(sorted); return 0; }
    for (size_t index = 0; index < connectionCount; ++index) {
        ordered[index].connection = &registry->connections[index];
        ordered[index].previousIndex = (uint32_t)index;
    }
    if (!arrayHeapSort(ordered, (int32_t)connectionCount, sizeof(*ordered), connectionDistanceOrder)) {
        free(ordered); free(sorted); return 0;
    }
    uint8_t newIndices[256];
    for (size_t index = 0; index < connectionCount; ++index)
        newIndices[ordered[index].previousIndex] = (uint8_t)index;
    for (int32_t id = 0; id < groupIdLimit; ++id) {
        CarRecoveryMutableGroup* owner = mutableGroup(groups, count, id);
        if (!owner) continue;
        for (int32_t index = 0; index < owner->group->poseCount; ++index) {
            CarRecoveryPose* pose = &owner->poses[index];
            const uint32_t previous = pose->flags & 255u;
            if (previous != 255u) pose->flags = (pose->flags & ~255u) | newIndices[previous];
        }
    }
    for (size_t index = 0; index < connectionCount; ++index)
        sorted[index] = *ordered[index].connection;
    if (connectionCount) memcpy(registry->connections, sorted, connectionCount * sizeof(*sorted));
    free(ordered);
    free(sorted);
    return 1;
}

namespace hp2 {
namespace {
float real(const std::uint8_t* bytes)
{
    const auto bits = ReadU32(bytes);
    float value;
    std::memcpy(&value, &bits, sizeof(value));
    Require(std::isfinite(value), "Recovery data contains a non-finite value");
    return value;
}

std::int32_t integer(const std::uint8_t* bytes)
{
    const auto bits = ReadU32(bytes);
    std::int32_t value;
    std::memcpy(&value, &bits, sizeof(value));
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

CarRecoveryData::CarRecoveryData(const std::vector<std::uint8_t>& track, const TrackRoute* route, bool reverse,
    const NativeTrackWorldFrame& frame)
{
    Chunk encoded{},authoredTraffic{};
    const auto waypointVersion=TrackNativeTrafficWaypointVersion(track);
    const bool waypointFeature=waypointVersion!=0;
    const auto metadataVersion=[&](const Chunk& chunk) {
        uint32_t version=30u;
        for(size_t p=chunk.payloadOffset;p<chunk.payloadOffset+chunk.size;p+=24u) {
            const auto* row=track.data()+p;
            if(ReadU32(row+8)==hashString("TrafficZoneInputVersion")) {
                const uint32_t authored=ReadU32(row+12);
                Require(version==30u && (authored==31u || authored==32u),"Traffic metadata repeats or has an unsupported input version");version=authored;
            }
        }
        return version;
    };
    bool hasTraffic31=false,hasTraffic32=false;
    for(const auto& chunk:ReadChunks(track))if(chunk.id==0x34146u) {
        const auto version=metadataVersion(chunk);hasTraffic31|=version==31u;hasTraffic32|=version==32u;
    }
    Require(!hasTraffic32 || hasTraffic31,"Traffic input32 has no preserved input31 table");
    const uint32_t selectedTrafficInput=hasTraffic32 && frame.nativePreparedInputVersion>=32u?32u:
        hasTraffic31 && frame.nativePreparedInputVersion>=31u?31u:30u;
    std::array<bool,255> profileOwners{},closedTrafficOwners{};
    struct TrafficZoneOwner {int source=-1,first=-1,last=-1,flags=0,previous=-1,next=-1;
        int firstSection=-1,lastSection=-1,firstEndpoint=-1,lastEndpoint=-1;bool present=false,links=false,sourceFrame=false;};
    std::array<TrafficZoneOwner,255> trafficZones{};
    bool zoneSchema=false;
    size_t profileOwnerCount=0;
    for(const auto& chunk:ReadChunks(track))if(chunk.id==0x34146u && metadataVersion(chunk)==selectedTrafficInput)
        for(size_t offset=0;offset<chunk.size;offset+=24u) {
            const auto* record=track.data()+chunk.payloadOffset+offset;
            const auto key=ReadU32(record+8);
            if(key==hashString("TrafficZoneSchemaV1")) {
                Require(!zoneSchema && waypointVersion==4u && ReadU32(record+12)==1u,
                    "Native traffic zones repeat or have an unsupported schema");zoneSchema=true;continue;
            }
            if(key==hashString("TrafficZoneOwner") || key==hashString("TrafficZoneLinks") || key==hashString("TrafficZoneSource")) {
                const auto id=ReadU32(record+12);Require(id<trafficZones.size(),"Native traffic zone exceeds byte group IDs");
                auto& zone=trafficZones[id];
                if(key==hashString("TrafficZoneOwner")) {
                    Require(!zone.present,"Native traffic zone repeats an interval owner");zone.present=true;
                    zone.source=integer(record);zone.first=integer(record+4);zone.last=integer(record+16);zone.flags=integer(record+20);
                } else if(key==hashString("TrafficZoneLinks")) {
                    Require(!zone.links,"Native traffic zone repeats a transition owner");zone.links=true;
                    zone.previous=integer(record);zone.next=integer(record+4);
                } else {
                    Require(!zone.sourceFrame,"Native traffic zone repeats a source endpoint owner");zone.sourceFrame=true;
                    zone.firstSection=integer(record);zone.lastSection=integer(record+4);
                    zone.firstEndpoint=integer(record+16);zone.lastEndpoint=integer(record+20);
                }
                continue;
            }
            if(key==hashString("TrafficClosedDirectionGroup")) {
                const auto id=ReadU32(record+12);
                Require(waypointVersion==4u && id<closedTrafficOwners.size() && !closedTrafficOwners[id],
                    "Native traffic flow repeats or has an unversioned closed direction");
                closedTrafficOwners[id]=true;continue;
            }
            if(key!=hashString("TrafficLaneProfileGroup"))continue;
            const auto id=ReadU32(record+12);
            Require(waypointVersion==4u && id<profileOwners.size() && !profileOwners[id],
                "Native traffic profile repeats or has an unversioned group owner");
            profileOwners[id]=true;++profileOwnerCount;
        }
    Require((waypointVersion==4u)==(profileOwnerCount!=0),
        "Native traffic profile version has no explicit group owners");
    for(size_t id=0;id<closedTrafficOwners.size();++id)
        Require(!closedTrafficOwners[id] || profileOwners[id],
            "Native closed traffic direction has no explicit profile owner");
    const bool zoneActive=zoneSchema && route && route->nativePreparedPaths &&
        frame.nativeAuthoredTrafficWaypoints && frame.nativePreparedInputVersion>=30u;
    for(size_t id=0;id<trafficZones.size();++id) {
        const auto& zone=trafficZones[id];
        Require(zoneSchema ? (profileOwners[id]==zone.present && zone.present==zone.links && zone.present==zone.sourceFrame) : (!zone.present&&!zone.links&&!zone.sourceFrame),
            "Native traffic zone has incomplete explicit owners");
        if(!zone.present)continue;
        Require(zone.source>=0 && zone.source<255 && zone.first>=0 && zone.last>=zone.first &&
            (zone.flags&~3)==0 && closedTrafficOwners[id]==((zone.flags&2)!=0),
            "Native traffic zone has invalid source interval or admission metadata");
        Require(route && zone.firstSection>=0 && zone.firstSection<route->sectionCount &&
            zone.lastSection>=0 && zone.lastSection<route->sectionCount &&
            zone.firstEndpoint>=-1 && zone.firstEndpoint<route->sourceEndpointCount &&
            zone.lastEndpoint>=-1 && zone.lastEndpoint<route->sourceEndpointCount,
            "Native traffic zone has an invalid source section or junction");
        for(const int target:{zone.previous,zone.next})Require(target==-1 ||
            (target>=0 && target<255 && trafficZones[target].present && !(trafficZones[target].flags&2)),
            "Native traffic zone transition enters a closed or absent owner");
        Require(!(zone.flags&2) || (zone.previous==-1&&zone.next==-1),"Closed native traffic zone retains a live transition");
    }
    unsigned recoveryTables=0;
    for (const auto& chunk : ReadChunks(track)) {
        if (chunk.id != 0x34121u) continue;
        ++recoveryTables;
        if(recoveryTables==1u)encoded=chunk;
        else if(recoveryTables==2u){Require(waypointFeature,"Track repeats unversioned recovery groups");authoredTraffic=chunk;}
        else {Require(waypointFeature && ((recoveryTables==3u && hasTraffic31) ||
                (recoveryTables==4u && hasTraffic32)),"Track repeats unversioned recovery groups");
            if((recoveryTables==3u && selectedTrafficInput==31u) ||
                (recoveryTables==4u && selectedTrafficInput==32u))authoredTraffic=chunk;}
    }
    Require(!hasTraffic31 || recoveryTables==(hasTraffic32?4u:3u),"Traffic input31/32 has no separate standard native table");
    Require(encoded.id != 0, "Track is missing its authored recovery groups");
    Require(!waypointFeature || (authoredTraffic.id && route && (route->sourceRoadFlags&2u)),
        "Native traffic waypoints require an explicit imported track and traffic table");
    const auto tableOffsets=[&](const Chunk& table) {
        std::vector<size_t> result;size_t offset=0;
        while(offset<table.size) {
            Require(table.size-offset>=1064,"Recovery group has a partial header");
            const auto count=integer(track.data()+table.payloadOffset+offset+16);
            // Original in-group replay references are signed16, not1024.
            Require(count>0 && count<=INT16_MAX,"Recovery group has an invalid point count");
            Require(static_cast<size_t>(count)<=(table.size-offset-1064)/112,"Recovery group has a partial point array");
            const size_t size=1064+static_cast<size_t>(count)*112;
            result.push_back(table.payloadOffset+offset);offset+=size;
        }
        return result;
    };
    auto offsets=tableOffsets(encoded);
    std::vector<bool> authoredGroups(offsets.size(),false);
    std::array<std::vector<uint16_t>,255> authoredPoseMaps;
    if(authoredTraffic.id && zoneSchema) {
        const auto replacements=tableOffsets(authoredTraffic);std::array<bool,255> seen{};
        std::array<size_t,255> originalById{};originalById.fill(SIZE_MAX);
        for(const auto at:offsets){const int id=half(track.data()+at+10);Require(id>=0&&id<255,"Original traffic source ID exceeds byte domain");originalById[id]=at;}
        if(zoneActive) {
            offsets.erase(std::remove_if(offsets.begin(),offsets.end(),[&](size_t at){return integer(track.data()+at+12)==1;}),offsets.end());
            authoredGroups.assign(offsets.size(),false);
        }
        for(const auto at:replacements) {
            const auto* input=track.data()+at;const int id=half(input+10);
            Require(id>=0&&id<255&&profileOwners[id]&&!seen[id]&&integer(input+12)==1,
                "Native zone table repeats an unowned traffic group");seen[id]=true;
            const auto& zone=trafficZones[id];Require(originalById[zone.source]!=SIZE_MAX,"Native zone lost its immutable original source");
            const auto* original=track.data()+originalById[zone.source];
            const int oldCount=integer(original+16),count=integer(input+16),expected=std::max(2,zone.last-zone.first+1);
            Require(integer(original+12)==1&&zone.last<oldCount&&count==expected&&
                std::memcmp(input,original,10)==0&&std::memcmp(input+20,original+20,1028)==0,
                "Native traffic zone changed source class metadata or its explicit pose interval");
            for(int p=0;p<count;++p) {
                const auto* point=input+1064+static_cast<size_t>(p)*112;
                const auto* old=original+1064+static_cast<size_t>(zone.first+std::min(p,zone.last-zone.first))*112;
                Require(ReadU32(point+40)==ReadU32(old+40)&&
                    (ReadU32(point+44)&~255u)==(ReadU32(old+44)&~255u)&&
                    (ReadU32(point+44)&255u)==255u&&std::memcmp(point+88,old+88,23)==0&&point[111]==id,
                    "Native traffic zone changed original progress, speed or control identity");
                for(int value=0;value<10;++value)(void)real(point+value*4);
                Require(real(point+24)>=0&&real(point+28)>=0,"Native traffic zone has a negative bank width");
                for(int lane=0;lane<20;++lane) {
                    const float across=static_cast<float>(half(point+48+lane*2))/256.0f;
                    Require((ReadU32(input+40+lane*48)&3u)!=0&&across>=-real(point+24)&&across<=real(point+28),
                        "Native traffic zone profile is disabled or outside its source bank");
                }
            }
            if(zoneActive){offsets.push_back(at);authoredGroups.push_back(true);}
        }
        for(size_t id=0;id<profileOwners.size();++id)Require(profileOwners[id]==seen[id],"Native zone table has an absent profile owner");
    } else if(authoredTraffic.id) {
        // Both inputs use the original group/pose format. Validate the
        // optional traffic-only table, then select byte offsets into ONE
        // decoded owner. Primary bytes retain old replay identities; there
        // is no second live controller, pose array or runtime fallback.
        const auto replacements=tableOffsets(authoredTraffic);std::array<bool,255> seen{};
        Require(!replacements.empty(),"Native waypoint traffic table is empty");
        for(const size_t at:replacements) {
            const auto* input=track.data()+at;const int id=half(input+10);
            Require(id>=0 && id<255 && !seen[id] && integer(input+12)==1,
                "Native waypoint override must uniquely own a traffic group");seen[id]=true;
            size_t index=0;while(index<offsets.size() && half(track.data()+offsets[index]+10)!=id)++index;
            Require(index<offsets.size(),"Native waypoint override has no original traffic group");
            const auto* original=track.data()+offsets[index];
            const int count=integer(input+16),oldCount=integer(original+16);
            const bool profiles=profileOwners[id];
            Require(integer(original+12)==1 && std::memcmp(input,original,16)==0 &&
                std::memcmp(input+20,original+20,1028)==0 &&
                ((waypointVersion==1u || profiles)?count==oldCount:count>=oldCount),
                "Native waypoint override changed original group/class metadata or removed controls");
            std::vector<uint16_t> remap;remap.reserve(static_cast<size_t>(oldCount));
            int previousOriginal=-1;
            for(int p=0;p<count;++p) {
                const auto* point=input+1064+static_cast<size_t>(p)*112;
                const int nextOriginal=previousOriginal+1;
                const auto* old=original+1064+static_cast<size_t>(nextOriginal)*112;
                const bool sameMetadata=nextOriginal<oldCount && (profiles?
                    std::memcmp(point+40,old+40,8)==0 && std::memcmp(point+88,old+88,24)==0:
                    std::memcmp(point+40,old+40,72)==0);
                if(sameMetadata) {
                    remap.push_back(static_cast<uint16_t>(p));previousOriginal=nextOriginal;
                } else {
                    Require((waypointVersion==2u || waypointVersion==4u) && !profiles && previousOriginal>=0 && nextOriginal<oldCount,
                        "Native waypoint override changed or reordered original control metadata");
                    const auto* previous=old-112;
                    constexpr uint32_t milestones=255u|(63u<<8)|(63u<<22);
                    const auto expectedFlags=(ReadU32(previous+44)&~milestones)|milestones;
                    const float progress=real(point+40),first=real(previous+40),last=real(old+40);
                    Require(progress>std::min(first,last) && progress<std::max(first,last) &&
                        ReadU32(point+44)==expectedFlags && std::memcmp(point+48,previous+48,64)==0,
                        "Inserted native waypoint changed source progress interval, links, lanes or speeds");
                    if(p && static_cast<int>(remap.back())!=p-1) {
                        const float preceding=real(point-112+40);
                        Require(last>first?progress>preceding:progress<preceding,
                            "Inserted native waypoint controls reverse their source progress");
                    }
                }
                for(int value=0;value<10;++value)(void)real(point+value*4);
                Require(real(point+24)>=0 && real(point+28)>=0,"Native waypoint corridor has a negative width");
                if(profiles)for(int lane=0;lane<20;++lane) {
                    const float across=static_cast<float>(half(point+48+lane*2))/256.0f;
                    Require((ReadU32(input+40+lane*48)&3u)!=0 &&
                        across>=-real(point+24) && across<=real(point+28),
                        "Native traffic profile is disabled or outside its explicit bank corridor");
                }
            }
            Require(remap.size()==static_cast<size_t>(oldCount) && remap.front()==0 && remap.back()==count-1,
                "Native waypoint override lost an original control or changed endpoint ownership");
            for(int value=0;value<4;++value)(void)real(input+1048+value*4);
            if(route->nativePreparedPaths && frame.nativeAuthoredTrafficWaypoints &&
                (waypointVersion!=4u || frame.nativePreparedInputVersion>=30u)) {
                Require(frame.nativePreparedInputVersion>=26u,"Authored traffic controls require native26 input identity");
                offsets[index]=at;authoredGroups[index]=true;
                authoredPoseMaps[id]=std::move(remap);
            }
        }
        for(size_t id=0;id<profileOwners.size();++id)
            Require(!profileOwners[id] || seen[id],"Native traffic profile owner has no full group override");
    }
    const int32_t groupIdLimit=route && (route->sourceRoadFlags&16u)?255:100;
    Require(!offsets.empty() && offsets.size() <= static_cast<size_t>(groupIdLimit), "Track has an invalid recovery group count");
    groups_.resize(offsets.size());
    poses_.resize(offsets.size());
    bool ids[255]{};
    for (std::size_t index = 0; index < offsets.size(); ++index) {
        const auto* bytes = track.data() + offsets[index];
        auto& group = groups_[index];
        group.id = half(bytes + 10);
        group.category = integer(bytes + 12);
        group.nativeTrafficPlacementEligible = 1;
        group.nativeAuthoredTrafficProfiles=group.category==1 && group.id>=0 && group.id<255 && profileOwners[group.id] &&
            authoredGroups[index] && frame.nativePreparedInputVersion>=30u;
        if(group.nativeAuthoredTrafficProfiles && closedTrafficOwners[group.id])group.nativeAuthoredTrafficProfiles|=2;
        if(zoneActive && group.category==1) {
            group.nativeAuthoredTrafficProfiles|=4;
            group.nativeTrafficPlacementEligible=(trafficZones[group.id].flags&1) && !(trafficZones[group.id].flags&2);
        }
        group.poseCount = integer(bytes + 16);
        group.flags = ReadU32(bytes + 24);
        if(zoneActive && group.category==1 && (trafficZones[group.id].flags&2))group.flags|=4u;
        for (int lane = 0; lane < 21; ++lane) {
            group.laneFlags[lane] = ReadU32(bytes + 40 + lane * 48);
            for (int property = 0; property < 11; ++property)
                group.laneProperties[lane][property] = ReadU32(bytes + 44 + lane * 48 + property * 4);
        }
        Require(group.id >= 0 && group.id < groupIdLimit && !ids[group.id], "Recovery group repeats an invalid ID");
        Require(group.category == 0 || group.category == 1, "Recovery group has an unsupported category");
        if(route && (route->sourceRoadFlags&16u)) {
            const int32_t first=trackRouteTrafficGroupFirst(route,1);
            const int32_t end=trackRouteTrafficGroupFirst(route,0)+trackRouteTrafficGroupCount(route);
            Require(group.category==0 ? group.id<route->sectionCount : (group.id>=first && group.id<end),
                "PCR1 recovery group lies outside its explicit ground/traffic bank");
        }
        ids[group.id] = true;
        for (int axis = 0; axis < 2; ++axis) {
            group.minimum[axis] = real(bytes + 1048 + axis * 4);
            group.maximum[axis] = real(bytes + 1056 + axis * 4);
        }
        frame.Bounds(group.minimum,group.maximum);
        auto& points = poses_[index];
        points.resize(static_cast<std::size_t>(group.poseCount));
        for (std::size_t pointIndex = 0; pointIndex < points.size(); ++pointIndex) {
            const auto* record = bytes + 1064 + pointIndex * 112;
            auto& point = points[pointIndex];
            for (int axis = 0; axis < 3; ++axis) {
                point.position[axis] = real(record + axis * 4);
            }
            for (int axis = 0; axis < 2; ++axis)
                point.direction[axis] = real(record + 12 + axis * 4);
            point.segmentLength = real(record + 20);
            point.halfWidths[0] = real(record + 24);
            point.halfWidths[1] = real(record + 28);
            point.routeDistance = real(record + 40);
            point.flags = ReadU32(record + 44);
            point.groupId = record[111];
            point.gradeAcross = real(record + 32);
            point.gradeAlong = real(record + 36);
            for (int lane = 0; lane < 21; ++lane) {
                point.laneOffsetsQuantized[lane] = half(record + 48 + lane * 2);
                point.laneSpeeds[lane] = record[90 + lane];
            }
            if(route && (route->sourceRoadFlags&2u)) {
                if(group.category==1 && group.id>=trackRouteTrafficGroupFirst(route,1) &&
                   group.id<trackRouteTrafficGroupFirst(route,0)+trackRouteTrafficGroupCount(route)) {
                    // Imported banks are centered on their own carriageway.
                    // The positive native-across edge is the source outside
                    // boundary in both travel directions. Mirror that nearer
                    // bound toward the median, never the full road's far edge
                    // out beyond the authored carriageway.
                    if(!authoredGroups[index])point.halfWidths[0]=point.halfWidths[1];
                } else if(group.category==0) {
                    // The importer retains the authored racing line in slot
                    // 20. Keep it as the normal goal, and retain the opposite
                    // authored half-road centre as the alternative. Keeping
                    // the second centre unconditionally can make both native
                    // choices the same line when the PC preference is there.
                    for(int lane=0;lane<10;lane+=2) {
                        const int preferred=point.laneOffsetsQuantized[20];
                        const int first=point.laneOffsetsQuantized[lane];
                        const int second=point.laneOffsetsQuantized[lane+1];
                        const auto alternative=std::abs(preferred-first)>std::abs(preferred-second)?first:second;
                        point.laneOffsetsQuantized[lane]=static_cast<int16_t>(preferred);
                        point.laneOffsetsQuantized[lane+1]=static_cast<int16_t>(alternative);
                        point.laneOffsetsQuantized[lane+10]=static_cast<int16_t>(-preferred);
                        point.laneOffsetsQuantized[lane+11]=static_cast<int16_t>(-alternative);
                    }
                }
            }
            // A reflection preserves route/node/connection identity and
            // every longitudinal speed. Native across is a directed side,
            // so reflect its signed lane offsets/grade and exchange bounds.
            if(frame.reflectLegacyY) {
                frame.Point(point.position);frame.Vector(point.direction);
                std::swap(point.halfWidths[0],point.halfWidths[1]);
                point.gradeAcross=-point.gradeAcross;
                for(auto& lane:point.laneOffsetsQuantized) {
                    Require(lane!=INT16_MIN,"Reflected lane offset exceeds signed native range");
                    lane=static_cast<int16_t>(-static_cast<int32_t>(lane));
                }
            }
            Require(point.groupId == group.id, "Recovery point references another group");
        }
        group.poses = points.data();
    }
    if(route && route->nativePreparedPaths && !route->sourceDriveCircuit) {
        // Open-source progress is a linear scalar on its original anchors,
        // not a periodic nearest-route reprojection of shifted traffic.
        for(size_t groupIndex=0;groupIndex<groups_.size();++groupIndex) {
            const auto& group=groups_[groupIndex];if(group.category!=0)continue;
            Require(group.id<route->sectionCount,"Prepared ground has no original source section");
            const auto& section=route->sections[group.id];auto& points=poses_[groupIndex];
            size_t previous=0,cursor=0;
            for(int32_t raw=0;raw<section.nodeCount;++raw) {
                const int32_t node=section.firstNode+raw;
                const float position[3]{route->nodes[node].point[0],route->nodes[node].point[1],route->sourceRoadNodes[node].elevation};
                while(cursor<points.size() && !std::equal(position,position+3,points[cursor].position))++cursor;
                Require(cursor<points.size(),"Prepared open progress lost its original source anchor");
                const float distance=(section.flags&1u)?-1.0f:route->nodes[node].distance;
                points[cursor].routeDistance=distance;
                if(raw>0 && cursor>previous+1) {
                    const auto& first=points[previous];const auto& last=points[cursor];
                    const double dx=static_cast<double>(last.position[0])-first.position[0];
                    const double dy=static_cast<double>(last.position[1])-first.position[1];
                    const double squared=dx*dx+dy*dy;
                    Require(squared>0,"Prepared open source interval has no finite geometry");
                    for(size_t p=previous+1;p<cursor;++p) {
                        const double weight=((points[p].position[0]-first.position[0])*dx+(points[p].position[1]-first.position[1])*dy)/squared;
                        points[p].routeDistance=(section.flags&1u)?-1.0f:static_cast<float>(first.routeDistance+(distance-first.routeDistance)*weight);
                    }
                }
                previous=cursor++;
            }
            for(;cursor<points.size();++cursor) {
                Require(std::equal(points[previous].position,points[previous].position+3,points[cursor].position),
                    "Prepared open source has an unexplained terminal record");
                points[cursor].routeDistance=points[previous].routeDistance;
            }
        }
    }
    // The native editor rejects ground intervals above24m (PAL1C1990/
    // 1C1A98). Derive its bounded-spacing input while retaining every raw
    // anchor and the independent PCR graph. Native23 explicitly selects
    // these pose IDs; older replay owners retain the original sparse view.
    std::array<std::vector<uint16_t>,255> densePoseIndices;
    if(route && (route->sourceRoadFlags&2u) && frame.nativeDenseGround){
        for(size_t index=0;index<groups_.size();++index){auto& group=groups_[index];
            if(group.category!=0)continue;
            auto original=std::move(poses_[index]);auto& points=poses_[index];points.clear();
            auto& remap=densePoseIndices[group.id];remap.resize(original.size());
            size_t required=1;
            for(size_t p=1;p<original.size();++p){const auto& a=original[p-1];const auto& b=original[p];
                const double length=std::hypot(static_cast<double>(b.position[0])-a.position[0],static_cast<double>(b.position[1])-a.position[1]);
                Require(std::isfinite(length) && length<=24.0*INT16_MAX,"PC ground segment exceeds its native dense view bound");
                required+=static_cast<size_t>(std::max(1.0,std::ceil(length/24.0)));
            }
            Require(required<=INT16_MAX,"Derived PC ground exceeds its native signed16 pose owner");
            points.reserve(required);
            const auto append=[&](const CarRecoveryPose& point){
                if(!points.empty()){auto& previous=points.back();previous.segmentLength=std::hypot(point.position[0]-previous.position[0],point.position[1]-previous.position[1]);}
                points.push_back(point);
            };
            append(original.front());remap[0]=0;
            for(size_t p=1;p<original.size();++p){const auto& a=original[p-1];const auto& b=original[p];
                const double length=std::hypot(static_cast<double>(b.position[0])-a.position[0],static_cast<double>(b.position[1])-a.position[1]);
                const int steps=static_cast<int>(std::max(1.0,std::ceil(length/24.0)));
                for(int s=1;s<steps;++s){const double weight=static_cast<double>(s)/steps;CarRecoveryPose point=a;
                    const auto blend=[&](float first,float last){return static_cast<float>(first+(static_cast<double>(last)-first)*weight);};
                    for(int axis=0;axis<3;++axis)point.position[axis]=blend(a.position[axis],b.position[axis]);
                    for(int side=0;side<2;++side)point.halfWidths[side]=blend(a.halfWidths[side],b.halfWidths[side]);
                    point.gradeAcross=blend(a.gradeAcross,b.gradeAcross);
                    // Every inserted centre lies on the outgoing a-to-b line.
                    // Its longitudinal derivative is a's slope, not a blend
                    // toward the different segment leaving b at the next bend.
                    point.gradeAlong=route->nativePreparedPaths && route->nativePreparedInputVersion>=26u?
                        a.gradeAlong:blend(a.gradeAlong,b.gradeAlong);
                    if(route->nativePreparedPaths)point.routeDistance=blend(a.routeDistance,b.routeDistance);
                    // Milestones remain exclusively on original anchors.
                    constexpr uint32_t milestones=255u|(63u<<8)|(63u<<22);
                    point.flags=(a.flags&~milestones)|milestones;
                    for(int lane=0;lane<21;++lane){
                        point.laneOffsetsQuantized[lane]=static_cast<int16_t>(std::lround(blend(static_cast<float>(a.laneOffsetsQuantized[lane]),static_cast<float>(b.laneOffsetsQuantized[lane]))));
                        point.laneSpeeds[lane]=static_cast<uint8_t>(std::lround(blend(static_cast<float>(a.laneSpeeds[lane]),static_cast<float>(b.laneSpeeds[lane]))));
                    }
                    append(point);
                }
                remap[p]=static_cast<uint16_t>(points.size());append(b);
            }
            group.poseCount=static_cast<int32_t>(points.size());group.poses=points.data();group.sourceDenseGround=1;
        }
    }
    // A geometric reflection reverses the traffic side. Only that reflected
    // frame needs the opposite authored guide in the original travel
    // direction. The unreflected wire already has positive own-across
    // traffic: swapping it as well reverses the side on mirrored layouts.
    // Older replay transport explicitly retains its old frame selection.
    const bool trafficFrame=route && (route->sourceRoadFlags&2u) &&
        ((route->nativePreparedPaths && !frame.nativeConditionalTrafficFrame) ||
            (frame.reflectLegacyY && frame.nativeTrafficHandedness));
    std::array<int32_t,255> oldPoseCounts{};
    std::array<int32_t,255> oldTerminalStarts{};
    if(trafficFrame) {
        const auto samePosition=[](const CarRecoveryPose& a,const CarRecoveryPose& b) {
            return a.position[0]==b.position[0] && a.position[1]==b.position[1] && a.position[2]==b.position[2];
        };
        const int first=trackRouteTrafficGroupFirst(route,1),opposing=trackRouteTrafficGroupFirst(route,0);
        const int count=trackRouteTrafficGroupCount(route);
        std::array<int32_t,255> byId{};byId.fill(-1);
        std::vector<std::vector<CarRecoveryPose>> sourceTraffic(groups_.size());
        for(size_t i=0;i<groups_.size();++i) {
            const auto& group=groups_[i];byId[group.id]=static_cast<int32_t>(i);
            if(group.category!=1)continue;
            sourceTraffic[i]=poses_[i];oldPoseCounts[group.id]=group.poseCount;
            int32_t terminal=group.poseCount-1;
            while(terminal>0 && poses_[i].back().segmentLength==0 && poses_[i][terminal-1].segmentLength==0 &&
                samePosition(poses_[i].back(),poses_[i][terminal-1]))--terminal;
            oldTerminalStarts[group.id]=terminal;
        }
        for(size_t i=0;i<groups_.size();++i) {
            auto& group=groups_[i];if(group.category!=1)continue;
            const bool forwardBank=group.id>=first && group.id<first+count;
            const int pair=forwardBank?opposing+(group.id-first):first+(group.id-opposing);
            Require((forwardBank || (group.id>=opposing && group.id<opposing+count)) && pair>=0 && pair<255 && byId[pair]>=0,
                "Imported traffic frame has no exact paired carriageway");
            const auto pairIndex=static_cast<size_t>(byId[pair]);
            Require(groups_[pairIndex].category==1,"Imported traffic pair is not a traffic chain");
            const auto& own=sourceTraffic[i];const auto& opposite=sourceTraffic[pairIndex];
            const size_t oppositeCount=static_cast<size_t>(oldTerminalStarts[pair])+1u;
            Require(oppositeCount>=2,"Imported traffic carriageway has no finite segment");
            const size_t ownTerminal=static_cast<size_t>(oldTerminalStarts[group.id]);
            const size_t ownControls=own.size()-ownTerminal;
            auto& points=poses_[i];points.clear();points.reserve(oppositeCount+ownControls-1u);
            for(size_t p=0;p<oppositeCount;++p) {
                auto point=opposite[oppositeCount-1-p];point.groupId=static_cast<uint8_t>(group.id);
                point.flags=(point.flags&~255u)|255u;
                std::swap(point.halfWidths[0],point.halfWidths[1]);point.gradeAcross=-point.gradeAcross;
                for(auto& lane:point.laneOffsetsQuantized) {
                    Require(lane!=INT16_MIN,"Reversed traffic lane offset exceeds signed native range");
                    lane=static_cast<int16_t>(-static_cast<int32_t>(lane));
                }
                points.push_back(point);
            }
            // The source banks have independent native subdivisions. Keep
            // every point of the selected carriageway, and derive its own
            // outgoing basis rather than resampling it to another count.
            const bool authoredBasis=route->nativePreparedInputVersion>=30u &&
                group.nativeAuthoredTrafficProfiles && groups_[pairIndex].nativeAuthoredTrafficProfiles;
            for(size_t p=0;p<points.size();++p) {
                const auto& other=points[p+1<points.size()?p+1:p-1];const float sign=p+1<points.size()?1.0f:-1.0f;
                const float dx=(other.position[0]-points[p].position[0])*sign;
                const float dy=(other.position[1]-points[p].position[1])*sign;
                const float length=std::hypot(dx,dy);
                Require(length>0 || authoredBasis,"Imported traffic frame contains a degenerate segment");
                points[p].segmentLength=length;
                if(authoredBasis) {
                    // These explicit native30 profiles are defined in the
                    // authored source road frame. Re-deriving that frame from
                    // the offset carrier curve moves their actual lane goals.
                    // Reverse the stored basis just as the offsets/gradeAcross
                    // were reversed above; repeated native control markers
                    // retain their finite authored basis and zero length.
                    points[p].direction[0]=-points[p].direction[0];
                    points[p].direction[1]=-points[p].direction[1];
                    points[p].gradeAlong=-points[p].gradeAlong;
                } else {
                    points[p].direction[0]=dx/length;points[p].direction[1]=dy/length;
                    points[p].gradeAlong=(other.position[2]-points[p].position[2])*sign/length;
                }
            }
            points.front().flags=(points.front().flags&~255u)|(own.front().flags&255u);
            points.back().flags=(points.back().flags&~255u)|(own[ownTerminal].flags&255u);
            if(ownControls>1) {
                points.back().segmentLength=0;
                for(size_t control=ownTerminal+1;control<own.size();++control) {
                    auto continuation=points.back();continuation.flags=(continuation.flags&~255u)|(own[control].flags&255u);
                    points.push_back(continuation);
                }
            }
            Require(points.size()<=INT16_MAX,"Imported paired traffic exceeds the signed native pose domain");
            group.poseCount=static_cast<int32_t>(points.size());group.poses=points.data();
            for(int axis=0;axis<2;++axis) {
                group.minimum[axis]=std::numeric_limits<float>::infinity();group.maximum[axis]=-group.minimum[axis];
                for(const auto& p:points){group.minimum[axis]=std::min(group.minimum[axis],p.position[axis]);group.maximum[axis]=std::max(group.maximum[axis],p.position[axis]);}
            }
        }
    }
    registry_.groups = groups_.data();
    registry_.groupCount = groups_.size();
    registry_.route = route;
    const bool reverseGeometry=reverse && !(route && (route->sourceRoadFlags&4u));
    registry_.reverse = reverseGeometry;
    Require(route && route->length > 0.0f && route->sectionCount > 0 && route->nodeCount > 0,
            "Recovery groups cannot be bound to an empty route");
    Chunk connections{};
    for (const auto& chunk : ReadChunks(track)) {
        if (chunk.id != 0x34122u) continue;
        Require(connections.id == 0, "Track repeats its road connections");
        connections = chunk;
    }
    if (connections.id != 0) {
        Require(connections.size % 12 == 0, "Road connections have a partial record");
        std::vector<size_t> originalConnectionRows;
        std::array<int32_t,255> retainedConnectionIds{};retainedConnectionIds.fill(-1);
        for(size_t row=0;row<connections.size/12;++row) {
            const auto* record=track.data()+connections.payloadOffset+row*12;
            if(zoneActive && record[0]>=route->sectionCount)continue;
            Require(row<retainedConnectionIds.size(),"Original road links exceed their byte source domain");
            retainedConnectionIds[row]=static_cast<int32_t>(originalConnectionRows.size());originalConnectionRows.push_back(row);
        }
        if(zoneActive)for(size_t gi=0;gi<groups_.size();++gi)if(groups_[gi].category==0)
            for(auto& pose:poses_[gi]) {
                const auto old=pose.flags&255u;if(old==255u)continue;
                Require(retainedConnectionIds[old]>=0,"Original ground point references a removed traffic connection");
                pose.flags=(pose.flags&~255u)|static_cast<uint32_t>(retainedConnectionIds[old]);
            }
        connections_.resize(originalConnectionRows.size());
        Require(connections_.size() <= 255, "Road connections exceed the authored point index range");
        for (std::size_t index = 0; index < connections_.size(); ++index) {
            const auto* record = track.data() + connections.payloadOffset + originalConnectionRows[index] * 12;
            auto& connection = connections_[index];
            connection.groupId = record[0];
            connection.flags = record[1];
            connection.poseIndex = ReadU16(record + 2);
            /* The load-time route pass replaces this field for every link.
             * Serialized scratch bits can be non-finite and are not data. */
            connection.routeDistance = 0.0f;
            connection.properties = ReadU32(record + 8);
            const auto* group = Group(connection.groupId);
            if(group && !authoredPoseMaps[group->id].empty()) {
                const auto& remap=authoredPoseMaps[group->id];
                Require(connection.poseIndex<remap.size(),"Authored traffic link has no original control owner");
                connection.poseIndex=remap[connection.poseIndex];
            }
            if(group && group->sourceDenseGround){
                const auto& remap=densePoseIndices[group->id];
                Require(connection.poseIndex<remap.size(),"Dense ground connection has no original anchor");
                connection.poseIndex=remap[connection.poseIndex];
            }
            if(trafficFrame && group && group->category==1 && connection.poseIndex!=0) {
                const int previousCount=oldPoseCounts[group->id];
                const int terminal=oldTerminalStarts[group->id];
                Require(connection.poseIndex>=terminal && connection.poseIndex<previousCount,
                    "Imported traffic frame link targets an unowned interior point");
                const int newTerminal=group->poseCount-(previousCount-terminal);
                connection.poseIndex=static_cast<uint16_t>(newTerminal+(connection.poseIndex-terminal));
            }
            Require(group && connection.poseIndex < group->poseCount,
                    "Road connection references an invalid authored point");
        }
    }
    registry_.connections = connections_.data();
    registry_.connectionCount = connections_.size();
    if(route->nativePreparedPaths) {
        // Native24 consumes the original AIP ribbons already serialized as
        // native polylines. No nearest paved road or synthesized floor owns
        // their geometry. The paired-bank pass above selects the literal PC
        // right/left half in either reflected world frame.
        for(size_t groupIndex=0;groupIndex<groups_.size();++groupIndex) {
            auto& group=groups_[groupIndex];
            group.nativePreparedPaths=1;
            if(group.category==1 && !group.nativeAuthoredTrafficProfiles) {
                std::fill(std::begin(group.laneFlags),std::end(group.laneFlags),0u);
                for(auto& point:poses_[groupIndex])
                    std::fill(std::begin(point.laneOffsetsQuantized),std::end(point.laneOffsetsQuantized),int16_t{0});
            }
        }
        // A normal imported racer branch is the native optional kind0.
        // Source-disabled links retain their authored low-priority kind1
        // for native29: FindFollowingBranches consumes kind0/1 queue order,
        // not the PC-only bit64. Promoting65 to64 makes the disabled branch
        // precede the normal road when Chopper chooses an attack departure.
        // Keep a sole fallback reachable; do not forbid whole road groups.
        for(auto& connection:connections_) {
            const auto* group=Group(connection.groupId);
            if(group && group->category==0 && (connection.flags&7u)==1u &&
                (route->nativePreparedInputVersion<29u || !(connection.flags&64u)))
                connection.flags=static_cast<uint8_t>(connection.flags&~7u);
        }
        if(zoneActive) {
            // Zone intervals own their own native endpoints. Retired traffic
            // links were removed above; no dangling old connection is left
            // targeting a point whose endpoint sentinel was cleared.
            const int oldFirst=(route->sourceRoadFlags&16u)?route->sourceTrafficFirst:50;
            const int oldOpposing=(route->sourceRoadFlags&16u)?oldFirst+route->sourceTrafficCount:(route->sourceRoadFlags&8u)?70:60;
            const auto chain=[&](int source){return source>=oldOpposing?source-oldOpposing:source-oldFirst;};
            std::array<int,255> previous{};previous.fill(-1);
            for(const auto& group:groups_) {
                if(group.category!=1)continue;auto& zone=trafficZones[group.id];
                if(zone.flags&2)continue;
                bool directInterval=false;
                if(selectedTrafficInput>=31u && zone.next>=0) {
                    const auto& next=trafficZones[zone.next];
                    directInterval=next.source==zone.source && next.first==zone.last;
                    if(directInterval)Require(!(next.flags&2) &&
                        trackRouteTrafficGroupForward(route,group.id)==trackRouteTrafficGroupForward(route,zone.next),
                        "Native traffic interval continuation changes its source direction bank");
                }
                if(zone.lastEndpoint>=0 && !directInterval) {
                    // This is the actual source TrafficChoose contract, not a
                    // proof flag on a random native branch: last legal cost1,
                    // otherwise the first least-cost source section. Cost>1
                    // owners are transit only and never enter spawn totals.
                    int selected=-1;uint32_t least=UINT32_MAX;
                    const auto& endpoint=route->sourceEndpoints[zone.lastEndpoint];
                    for(int s=0;s<endpoint.count;++s)for(const auto& candidate:groups_) {
                        if(candidate.category!=1)continue;const auto& next=trafficZones[candidate.id];
                        if((next.flags&2)||chain(next.source)==chain(zone.source)||
                            (selectedTrafficInput>=32u && trackRouteTrafficGroupForward(route,candidate.id)!=
                                trackRouteTrafficGroupForward(route,group.id))||
                            next.firstSection!=endpoint.sections[s]||next.firstEndpoint!=zone.lastEndpoint)continue;
                        const auto cost=route->sourceSectionUseCounts[next.firstSection];
                        if(cost==1u||(least!=1u&&cost<least)){selected=candidate.id;least=cost;}
                    }
                    if(zone.next!=selected)Require(false,std::string("Native traffic zone junction differs from actual source cost preference; owner=")+
                        std::to_string(group.id)+" source="+std::to_string(zone.source)+" endpoint="+std::to_string(zone.lastEndpoint)+
                        " stored_next="+std::to_string(zone.next)+" expected_next="+std::to_string(selected)+
                        " input="+std::to_string(selectedTrafficInput));
                    zone.next=selected;
                }
                if(zone.next>=0)previous[zone.next]=group.id;
            }
            for(const auto& group:groups_)if(group.category==1) {
                auto& zone=trafficZones[group.id];
                Require(zone.previous==previous[group.id],"Native traffic zone previous endpoint differs from actual outgoing links");
                zone.previous=previous[group.id];
            }
            const auto append=[&](CarRecoveryPose& owner,int target,int pose,uint8_t flags) {
                if(target<0)return;
                const auto* group=Group(static_cast<uint8_t>(target));
                Require(group&&group->category==1&&!(group->nativeAuthoredTrafficProfiles&2)&&pose>=0&&pose<group->poseCount,
                    "Native traffic zone transition targets an inadmissible owner");
                for(size_t index=0;index<connections_.size();++index) {
                    const auto& existing=connections_[index];
                    if(existing.groupId==target&&existing.poseIndex==pose&&existing.flags==flags&&existing.properties==0u) {
                        owner.flags=(owner.flags&~255u)|static_cast<uint32_t>(index);return;
                    }
                }
                Require(connections_.size()<255,"Native traffic zones exceed byte connection capacity");
                owner.flags=(owner.flags&~255u)|static_cast<uint32_t>(connections_.size());
                connections_.push_back({static_cast<uint8_t>(target),flags,static_cast<uint16_t>(pose),0.0f,0u});
            };
            for(size_t gi=0;gi<groups_.size();++gi) {
                const auto& group=groups_[gi];if(group.category!=1)continue;
                const auto& zone=trafficZones[group.id];auto& points=poses_[gi];
                Require(group.nativeAuthoredTrafficProfiles&4,"Native zone bank contains a legacy traffic owner");
                for(auto& point:points)point.flags=(point.flags&~255u)|255u;
                if(zone.previous>=0) {
                    const auto* before=Group(static_cast<uint8_t>(zone.previous));
                    Require(before&&trafficZones[zone.previous].next==group.id,"Traffic zone previous transition has no actual outgoing source");
                    append(points.front(),zone.previous,before->poseCount-1,10u);
                }
                if(zone.next>=0) {
                    Require(trafficZones[zone.next].previous>=0,"Traffic zone following endpoint has no reciprocal native link");
                    append(points.back(),zone.next,0,2u);
                }
            }
            registry_.connections=connections_.data();registry_.connectionCount=connections_.size();
        } else {
        struct Chain {std::vector<int> sections;int start,end;};
        std::vector<Chain> chains;
        const auto incoming=[&](int endpoint){int count=0;for(int s=0;s<route->sectionCount;++s)count+=route->sourceSectionEndpoints[s*2+1]==endpoint;return count;};
        const auto outgoing=[&](int endpoint){std::vector<int> next;for(int s=0;s<route->sectionCount;++s)if(route->sourceSectionEndpoints[s*2]==endpoint)next.push_back(s);return next;};
        std::vector<bool> included(static_cast<size_t>(route->sectionCount));
        for(int section=0;section<route->sectionCount;++section) {
            const int start=route->sourceSectionEndpoints[section*2];
            if(incoming(start)==1 && outgoing(start).size()==1)continue;
            Chain chain{{section},start,route->sourceSectionEndpoints[section*2+1]};
            while(incoming(chain.end)==1 && outgoing(chain.end).size()==1) {
                const int next=outgoing(chain.end).front();
                Require(std::find(chain.sections.begin(),chain.sections.end(),next)==chain.sections.end(),
                    "Prepared source chain unexpectedly closes without a junction");
                chain.sections.push_back(next);chain.end=route->sourceSectionEndpoints[next*2+1];
            }
            for(const int s:chain.sections){Require(!included[s],"Prepared source chains overlap");included[s]=true;}
            chains.push_back(std::move(chain));
        }
        Require(chains.size()==static_cast<size_t>(trackRouteTrafficGroupCount(route)) &&
            std::all_of(included.begin(),included.end(),[](bool value){return value;}),
            "Prepared original chains differ from actual native traffic owners");
        for(int bank=0;bank<2;++bank)for(size_t ci=0;ci<chains.size();++ci) {
            const bool reverseBank=bank==0;
            const int first=trackRouteTrafficGroupFirst(route,!reverseBank);
            const int id=first+static_cast<int>(ci);
            auto* group=const_cast<CarRecoveryGroup*>(Group(static_cast<uint8_t>(id)));
            Require(group && group->category==1,"Prepared source chain has no native traffic group");
            group->nativeTrafficPlacementEligible=std::all_of(chains[ci].sections.begin(),chains[ci].sections.end(),
                [&](int section){return route->sourceSectionUseCounts[section]==1u;})?1:0;
            if(group->nativeAuthoredTrafficProfiles&2)group->nativeTrafficPlacementEligible=0;
            auto& points=poses_[static_cast<size_t>(group-groups_.data())];
            const int start=reverseBank?chains[ci].end:chains[ci].start;
            const int end=reverseBank?chains[ci].start:chains[ci].end;
            const auto select=[&](int endpoint,bool previous) {
                Require(endpoint>=0 && endpoint<route->sourceEndpointCount,"Prepared chain has an invalid source endpoint");
                TrackSourcePathState path{};path.route=route;
                path.current.direction=(reverseBank?-1:1)*(previous?-1:1);
                const auto& owner=route->sourceEndpoints[endpoint];
                const int selected=trackSourcePathTrafficChoose(nullptr,&path,owner.sections,owner.count,endpoint);
                if(route->nativePreparedInputVersion>=30u && profileOwnerCount) {
                    // Explicit map-authored flow owns direction, not the source
                    // chooser's ability to reverse every cost1 physical bank.
                    // Keep its insertion-order last-cost1 preference among
                    // legal native incoming/outgoing roads. No geometry search.
                    int choice=-1;uint32_t least=UINT32_MAX;
                    for(int oi=0;oi<owner.count;++oi)for(size_t candidate=0;candidate<chains.size();++candidate)
                        for(int candidateBank=0;candidateBank<2;++candidateBank) {
                            if(candidate==ci)continue;
                            const bool backward=candidateBank==0;
                            const int candidateId=trackRouteTrafficGroupFirst(route,!backward)+static_cast<int>(candidate);
                            const auto* admitted=Group(static_cast<uint8_t>(candidateId));
                            if(!admitted || (admitted->nativeAuthoredTrafficProfiles&2) ||
                                !std::all_of(chains[candidate].sections.begin(),chains[candidate].sections.end(),
                                    [&](int s){return route->sourceSectionUseCounts[s]==1u;}))continue;
                            const int section=(backward!=previous)?chains[candidate].sections.back():chains[candidate].sections.front();
                            const int joined=(backward!=previous)?chains[candidate].end:chains[candidate].start;
                            if(joined!=endpoint || section!=owner.sections[oi])continue;
                            const auto cost=route->sourceSectionUseCounts[section];
                            if(cost==1u || (least!=1u && cost<least)){choice=candidateId;least=cost;}
                        }
                    return choice;
                }
                if(selected<0)return -1;
                for(size_t candidate=0;candidate<chains.size();++candidate) {
                    const int section=path.current.direction>0?chains[candidate].sections.front():chains[candidate].sections.back();
                    const int entered=path.current.direction>0?chains[candidate].start:chains[candidate].end;
                    if(section==selected && entered==endpoint)return first+static_cast<int>(candidate);
                }
                // An open endpoint has no section in the requested direction.
                // The PC chooser's fallback must not create a reversed link.
                return -1;
            };
            const int before=select(start,true),next=select(end,false);
            int startLink=-1,endLink=-1;
            for(const auto& point:points) {
                const unsigned index=point.flags&255u;if(index==255u)continue;
                Require(index<connections_.size(),"Prepared traffic point has an invalid native connection");
                auto& connection=connections_[index];
                if(connection.flags&8u)startLink=static_cast<int>(index);
                else if((connection.flags&7u)==2u)endLink=static_cast<int>(index);
                else connection.flags=static_cast<uint8_t>(connection.flags|64u);
            }
            // The original wire already owns its endpoint records and byte
            // IDs. Rewrite only their target according to the actual source
            // insertion-order last-cost1/otherwise-least continuation.
            if(before>=0) {
                Require(startLink>=0,"Prepared source previous chain has no native endpoint record");
                auto& connection=connections_[startLink];
                connection.groupId=static_cast<uint8_t>(before);
                connection.poseIndex=static_cast<uint16_t>(Group(connection.groupId)->poseCount-1);
                connection.flags=10;
            }
            if(next>=0) {
                Require(endLink>=0,"Prepared source following chain has no native endpoint record");
                auto& connection=connections_[endLink];
                connection.groupId=static_cast<uint8_t>(next);connection.poseIndex=0;connection.flags=2;
            }
            points.front().flags=(points.front().flags&~255u)|static_cast<uint32_t>(before>=0?startLink:255);
            points.back().flags=(points.back().flags&~255u)|static_cast<uint32_t>(next>=0?endLink:255);
            if(group->nativeAuthoredTrafficProfiles&2) {
                points.front().flags=(points.front().flags&~255u)|255u;
                points.back().flags=(points.back().flags&~255u)|255u;
            }
        }
        }
    }
    std::vector<CarRecoveryMutableGroup> mutableGroups;
    for (std::size_t index = 0; index < groups_.size(); ++index) {
        mutableGroups.push_back({&groups_[index], poses_[index].data()});
        for (const auto& point : poses_[index])
            Require((point.flags & 255u) == 255u || (point.flags & 255u) < connections_.size(),
                    "Recovery point references an invalid road connection");
    }
    Require(carRecoveryPreprocess(&registry_, mutableGroups.data(), mutableGroups.size(), !reverseGeometry) != 0,
            "Road groups and connections cannot be prepared on the authored route");
    if(route->sourceRoadFlags&2u){
        sourceAnchors_.resize(static_cast<size_t>(route->nodeCount));
        for(int32_t section=0;section<route->sectionCount;++section){const auto* group=Group(static_cast<uint8_t>(section));
            Require(group && group->category==0,"PC source section has no native ground owner");int32_t cursor=0;
            for(int32_t raw=0;raw<route->sections[section].nodeCount;++raw){const int32_t node=route->sections[section].firstNode+raw;
                const float point[3]{route->nodes[node].point[0],route->nodes[node].point[1],route->sourceRoadNodes[node].elevation};
                while(cursor<group->poseCount && !std::equal(point,point+3,group->poses[cursor].position))++cursor;
                Require(cursor<group->poseCount,"PC source anchor is absent from its ordered native ground view");
                sourceAnchors_[node]=&group->poses[cursor++];
            }
        }
        registry_.sourceAnchors=sourceAnchors_.data();registry_.sourceAnchorCount=sourceAnchors_.size();
    }
}

const CarRecoveryGroup* CarRecoveryData::Group(std::uint8_t id) const noexcept
{
    for (const auto& group : groups_) if (group.id == id) return &group;
    return nullptr;
}

std::vector<CarRecoveryMutableGroup> CarRecoveryData::MutableGroups()
{
    std::vector<CarRecoveryMutableGroup> views;
    views.reserve(groups_.size());
    for (std::size_t index = 0; index < groups_.size(); ++index)
        views.push_back({&groups_[index], poses_[index].data()});
    return views;
}

} // namespace hp2

int32_t arrayHeapSort(void* array, int32_t count, size_t stride, ArraySortCompare compare)
{
    if (count < 2) return 1;
    unsigned char* elements = static_cast<unsigned char*>(array);
    unsigned char* temporary = static_cast<unsigned char*>(malloc(stride));
    if (!temporary) return 0;
    int32_t remaining = count;
    int32_t first = count / 2 + 1;
    for (;;) {
        if (first < 2) {
            memcpy(temporary, elements + (size_t)(remaining - 1) * stride, stride);
            --remaining;
            memcpy(elements + (size_t)remaining * stride, elements, stride);
            if (remaining == 1) {
                memcpy(elements, temporary, stride);
                break;
            }
        } else {
            --first;
            memcpy(temporary, elements + (size_t)(first - 1) * stride, stride);
        }
        int32_t destination = first - 1;
        int32_t child = first * 2;
        while (child <= remaining) {
            if (child < remaining && compare(elements + (size_t)(child - 1) * stride,
                                              elements + (size_t)child * stride) < 0.0f)
                ++child;
            if (compare(temporary, elements + (size_t)(child - 1) * stride) < 0.0f) {
                memcpy(elements + (size_t)destination * stride,
                       elements + (size_t)(child - 1) * stride, stride);
                destination = child - 1;
                child *= 2;
            } else {
                child = remaining + 1;
            }
        }
        memcpy(elements + (size_t)destination * stride, temporary, stride);
    }
    free(temporary);
    return 1;
}


// Individual TrackRoute methods: PAL1C1990 and PAL1C1A98.
int32_t trackRouteEditorUpdateSegment(CarRecoveryMutableGroup* group,int32_t index)
{
    if(index>=group->group->poseCount-1)return 0;
    CarRecoveryPose* point=&group->poses[index];
    CarRecoveryPose* next=&group->poses[index+1];
    const float dx=next->position[0]-point->position[0];
    const float dy=next->position[1]-point->position[1];
    point->direction[0]=dx;point->direction[1]=dy;
    const float yy=dy*dy,xx=point->direction[0]*point->direction[0];
    point->segmentLength=sqrtf(xx+yy);
    const float dz=next->position[2]-point->position[2];
    const float grade=finiteRatio(dz,point->segmentLength);
    point->gradeAlong=grade;next->gradeAlong=grade;
    vectorNormalize2(point->direction,point->direction);
    return point->segmentLength>24.0f||point->segmentLength<4.0f;
}

int32_t trackRouteEditorMovePoint(CarRecoveryMutableGroup* group,int32_t index,const float point[4])
{
    if(index<0||index>=group->group->poseCount)return 1;
    CarRecoveryPose* pose=&group->poses[index];
    pose->position[0]=point[0];pose->position[1]=point[1];
    /* The original editor stores the supplied X in the elevation cell too. */
    pose->position[2]=point[0];
    int32_t result=trackRouteEditorUpdateSegment(group,index);
    if(index>0)result+=trackRouteEditorUpdateSegment(group,index-1);
    return result;
}
