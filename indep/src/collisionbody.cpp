#include "indep/inc/AnimatedDriver.hpp"
#include "indep/inc/CarDamage.hpp"
#include "indep/inc/Pursuit.hpp"
#include "indep/inc/CarDriver.hpp"
#include "indep/inc/Munitions.hpp"
#include "indep/inc/CollisionBody.hpp"
#include "indep/inc/Car.hpp"
#include "indep/inc/VoronoiClip.hpp"
#include "indep/inc/Smokeable.hpp"
#include "indep/inc/Contact.hpp"
#include "indep/inc/Collision.hpp"
#include "bware/inc/bMath.hpp"
#include "indep/inc/World.hpp"
#include "bware/inc/bWare.hpp"

#include <limits.h>
#include <math.h>
#include <stddef.h>
#include <string.h>
#include <new>
#include <algorithm>
#include <vector>
#include <cmath>
#include <cstdio>
#include <iterator>

// PAL InitCollision21E5C8 creates an expandable32-slot bSlotPool.
// Malloc258158..258178 expands by (32>>2)+1 without moving live slots.
struct CollisionImpactBlock {
    CollisionImpactBlock* next{};
    CollisionImpact impacts[(32>>2)+1]{};
};

// Explicit PC import storage. Published physical owners never move when a
// denser imported mesh outgrows the initial PAL pools. Growth follows the
// original bSlotPool quarter-plus-one allocation rule, not a gameplay limit.
struct CollisionPairBlock {CollisionPairBlock* next{};CollisionPair slots[(256>>2)+1]{};};
struct CollisionContactBlock {CollisionContactBlock* next{};CollisionQueuedContact slots[(48>>2)+1]{};};
struct CollisionTerrainBlock {CollisionTerrainBlock* next{};CollisionTerrainShape slots[(160>>2)+1]{};};

size_t collisionSystemTerrainSlotCount(const CollisionSystem* system)
{return system->terrainCapacity+system->terrainExtraCapacity;}
CollisionTerrainShape* collisionSystemTerrainSlot(CollisionSystem* system,size_t index)
{
    if(index<system->terrainCapacity)return &system->terrainShapes[index];
    index-=system->terrainCapacity;
    for(auto* block=system->terrainBlocks;block;block=block->next) {
        if(index<std::size(block->slots))return &block->slots[index];
        index-=std::size(block->slots);
    }
    return nullptr;
}
size_t collisionSystemPairSlotCount(const CollisionSystem* system)
{return system->pairCapacity+system->pairExtraCapacity;}
size_t collisionSystemContactSlotCount(const CollisionSystem* system)
{return system->contactCapacity+system->contactExtraCapacity;}

void collisionSystemEnableImportedStorage(CollisionSystem* system)
{
    if(system && system->space)system->space->importedStorage=true;
}

int32_t collisionSpaceEnsureIdCapacity(CollisionSpace* space,int32_t requested)
{
    if(!space || requested<0)return 0;
    if(requested<=space->ids.size)return 1;
    // Shape IDs and native snapshot transfers are signed16, independent of
    // pointer size. Reject an unrepresentable owner before any publication.
    if(!space->importedStorage || requested>32767)return 0;
    const int32_t old=space->ids.size;
    const int32_t count=std::max(requested,std::min(32767,old+(old>>2)+1));
    auto byId=space->byId;byId.resize(count,nullptr);
    auto occupied=space->occupied;occupied.resize((count+7)/8,0);
    std::vector<uint8_t> bits((static_cast<size_t>(count)*count+7)/8,0);
    // Repack only on actual growth. Original206 masks keep their exact
    // stride; no quadratic maximum-sized bitmap is reserved at startup.
    for(int32_t first=0;first<old;++first)for(int32_t second=0;second<old;++second) {
        const size_t before=static_cast<size_t>(first)*old+second;
        if(space->pairBits[before>>3]&(1u<<(before&7))) {
            const size_t after=static_cast<size_t>(first)*count+second;
            bits[after>>3]|=static_cast<uint8_t>(1u<<(after&7));
        }
    }
    std::vector<CollisionParticipant*> participants;
    if(space->collisionSystem){participants=space->collisionSystem->participants;participants.resize(count,nullptr);}
    space->byId.swap(byId);space->occupied.swap(occupied);space->pairBits.swap(bits);
    if(space->collisionSystem)space->collisionSystem->participants.swap(participants);
    space->ids.size=count;space->ids.occupied=space->occupied.data();
    return 1;
}

static CollisionTerrainShape* freeTerrainSlot(CollisionSystem* system)
{
    for(size_t i=0;i<collisionSystemTerrainSlotCount(system);++i) {
        auto* slot=collisionSystemTerrainSlot(system,i);if(!slot->occupied)return slot;
    }
    if(!system->space->importedStorage)return nullptr;
    auto** tail=&system->terrainBlocks;while(*tail)tail=&(*tail)->next;
    auto* block=new(std::nothrow) CollisionTerrainBlock{};if(!block)return nullptr;
    *tail=block;system->terrainExtraCapacity+=std::size(block->slots);
    return &block->slots[0];
}

CollisionShape* collisionBodyById(const CollisionSpace* space, int16_t id)
{
    if (!space || id < 0 || id >= space->ids.size) return nullptr;
    return space->byId[id];
}

void collisionIdMark(CollisionIdPool* pool, int32_t id)
{
    if (pool->nextFree == id) {
        int32_t candidate = id + 1;
        while (candidate < pool->size && (pool->occupied[candidate >> 3] & (1u << (candidate & 7)))) ++candidate;
        pool->nextFree = candidate;
    }
    pool->occupied[id >> 3] |= (uint8_t)(1u << (id & 7));
}

void collisionIdRelease(CollisionIdPool* pool, int32_t id)
{
    pool->occupied[id >> 3] &= (uint8_t)~(1u << (id & 7));
    if (id < pool->nextFree) pool->nextFree = id;
}

int32_t collisionIdAcquire(CollisionIdPool* pool)
{
    if(pool->nextFree>=pool->size && pool->owner)
        collisionSpaceEnsureIdCapacity(pool->owner,pool->size+1);
    const int32_t id = pool->nextFree;
    if (id >= pool->size) return -1;
    collisionIdMark(pool, id);
    return id;
}

int32_t collisionShapeCompare(const CollisionShape* first, const CollisionShape* second)
{
    if (second->maximum[0] < first->maximum[0]) return 1;
    if (first->maximum[0] < second->maximum[0]) return 0;
    return second->id < first->id;
}

void collisionShapeLock(CollisionShape* shape) { shape->locks = (uint8_t)(shape->locks + 1u); }
void collisionShapeUnlock(CollisionShape* shape) { if (shape->locks) --shape->locks; }

void collisionShapeCopyVelocityPair(const CollisionShape* shape, float linear[4], float angular[4])
{
    memcpy(linear, shape->body->linearVelocity, 3 * sizeof(float));
    memcpy(angular, shape->body->angularVelocity, 3 * sizeof(float));
    linear[3]=angular[3]=0.0f;
}

int32_t collisionShapeOverlapsBounds(const CollisionShape* shape, const float minimum[2], const float maximum[2], float margin)
{
    return shape->minimum[0] <= maximum[0] + margin && minimum[0] - margin <= shape->maximum[0]
        && shape->minimum[1] <= maximum[1] + margin && minimum[1] - margin <= shape->maximum[1];
}

int32_t collisionShapesOverlap(const CollisionShape* first, const CollisionShape* second, float margin)
{
    return first->minimum[0] <= second->maximum[0] + margin && second->minimum[0] - margin <= first->maximum[0]
        && first->minimum[1] <= second->maximum[1] + margin && second->minimum[1] - margin <= first->maximum[1];
}

void collisionParticipantRefresh(CollisionParticipant* participant)
{
    CollisionShape* shape=participant->shape;
    if (participant->movement) {
        shape->body=shape->bodyMode ? carMovementCollisionBody(participant->movement) : NULL;
        VehicleState* state=carMovementState(participant->movement);
        shape->vehicle.position=state->position;
        shape->vehicle.velocity=state->velocity;
        shape->vehicle.orientation=state->orientation;
    } else if (participant->breakable) shape->body=&participant->breakable->body;
}

int32_t collisionParticipantYawSensitive(const CollisionParticipant* participant)
{
    const int kind=participant->shape->kind;
    if (kind<0) return 0;
    if (kind<3) return 1;
    return kind==3 && (participant->polygon->flags&2)!=0;
}

static float* positionOf(const CollisionShape* shape)
{
    return shape->bodyMode ? shape->body->motion.position : shape->vehicle.position;
}
static const float* velocityOf(const CollisionShape* shape)
{
    return shape->bodyMode ? shape->body->linearVelocity : shape->vehicle.velocity;
}
static const float* frameOf(const CollisionShape* shape)
{
    return shape->bodyMode ? shape->body->motion.orientation : shape->vehicle.orientation;
}

// Native failure diagnostics only. Distinguish the original candidate/cache
// limits from the imported finite-face pool; never turn a missing contact
// into a successful collision step or change the source limits here.
static CollisionSystemResult terrainCapacityFailure(CollisionSystem* system,const char* stage,
    const CollisionShape* shape,const TerrainTopology* topology,size_t requested,size_t capacity)
{
    size_t ground=0,edges=0,finite=0,cache=0;
    for(size_t i=0;i<collisionSystemTerrainSlotCount(system);++i) {
        const auto& t=*collisionSystemTerrainSlot(system,i);if(!t.occupied)continue;
        if(t.participant.importedFiniteFace)++finite;
        else if(t.importedOwner)++edges;
        else ++ground;
    }
    if(topology)for(size_t i=0;i<topology->cacheCapacity;++i)if(topology->cache[i].occupied)++cache;
    const float* position=shape ? positionOf(shape):nullptr;
    char detail[768]{};
    std::snprintf(detail,sizeof(detail),
        "stage=%s shape=%d label=%s position=(%.6f,%.6f,%.6f) requested=%zu limit=%zu terrain=%zu/%zu ground=%zu edges=%zu finite=%zu cache=%zu/%zu",
        stage,shape?shape->id:-1,shape?shape->label:"none",
        position?position[0]:0.0f,position?position[1]:0.0f,position?position[2]:0.0f,
        requested,capacity,ground+edges+finite,collisionSystemTerrainSlotCount(system),ground,edges,finite,
        cache,topology?topology->cacheCapacity:0);
    hp2::platform::RecordSessionEvent("collision.terrain_capacity",detail);
    std::fprintf(stderr,"COLLISION_TERRAIN_CAPACITY %s\n",detail);
    return system->result=COLLISION_SYSTEM_TERRAIN_CAPACITY;
}

static constexpr uint32_t kImportedFiniteFaceTag=0x80000000u;
static bool importedSweptBounds(const CollisionShape* shape,float minimum[3],float maximum[3]);

static bool importedTerrainPairAllows(const CollisionParticipant* first,const CollisionParticipant* second)
{
    const auto* fixed=first->importedFiniteFace?first:second->importedFiniteFace?second:nullptr;
    if(fixed) {
        const auto* moving=fixed==first?second:first;
        if(moving->importedFiniteFace || !moving->shape->active || !moving->terrain ||
           moving->terrain->topology!=fixed->importedFiniteTopology)return false;
        float minimum[3],maximum[3];
        return importedSweptBounds(moving->shape,minimum,maximum) &&
            terrainImportedFiniteFaceAllows(moving->terrain,fixed->importedFiniteFace,minimum,maximum);
    }
    fixed=first->shape->kind==3 && first->polygon?first:
        second->shape->kind==3 && second->polygon?second:nullptr;
    if(!fixed)return true;
    // Both terrain constructors embed shape first and bind this exact
    // participant. A resident polygon can have been admitted by a different
    // car/floor; the global XY broadphase must not bypass source admission.
    static_assert(offsetof(CollisionTerrainShape,shape)==0,"Terrain shape lost its embedded collision owner");
    const auto* terrain=reinterpret_cast<const CollisionTerrainShape*>(fixed->shape);
    const auto* topology=terrain->topology;
    if(!topology || !topology->importedGroundCount || topology->nativePreparedInputVersion<51u)return true;
    const auto* moving=fixed==first?second:first;
    if(&terrain->participant!=fixed || !terrain->occupied || terrain->polygon!=fixed->polygon ||
       !moving->shape->active || !moving->terrain || moving->terrain->topology!=topology)return false;
    if(fixed->polygon->encoded)return terrainImportedLayerAllows(moving->terrain,fixed->polygon);
    if(terrain->importedOwner!=moving->shape || terrain->importedEdgeIndex>=topology->importedEdgeCount)return false;
    const auto& edge=topology->importedEdges[terrain->importedEdgeIndex];
    const auto layer=moving->terrain->importedGroundLayer;
    if(layer && (edge.sourceFlags&15u) && layer!=(edge.sourceFlags&15u))return false;
    float minimum[3],maximum[3];
    return importedSweptBounds(moving->shape,minimum,maximum) &&
        terrainImportedBoundaryEdgeAllows(moving->terrain,&edge,minimum,maximum);
}

void collisionSpaceInitialize(CollisionSpace* space)
{
    *space=CollisionSpace{};
    space->root.next = space->root.previous = &space->root;
    space->ids.size = COLLISION_ID_COUNT;
    space->byId.assign(COLLISION_ID_COUNT,nullptr);
    space->occupied.assign((COLLISION_ID_COUNT+7)/8,0);
    space->pairBits.assign(COLLISION_PAIR_BYTES,0);
    space->ids.occupied = space->occupied.data();space->ids.owner=space;
}

uint32_t collisionPairMask(const CollisionSpace* space, const CollisionShape* first, const CollisionShape* second)
{
    if (first->id < 0 || second->id < 0) return 0;
    const size_t bit = static_cast<size_t>(first->id) * space->ids.size + second->id;
    return space->pairBits[bit >> 3] & (1u << (bit & 7));
}

CollisionShape* collisionShapeInitialize(CollisionSpace* space, CollisionShape* shape, int32_t id, int8_t kind)
{
    shape->kind = kind;
    shape->id = (int16_t)id;
    if (id >= 0) {
        collisionIdMark(&space->ids, shape->id);
        space->byId[shape->id] = shape;
    }
    ++space->shapeCount;
    if (space->peakShapeCount < space->shapeCount) space->peakShapeCount = space->shapeCount;
    shape->label[0] = '\0';
    shape->userData = NULL;
    shape->next = space->root.next;
    shape->previous = &space->root;
    space->root.next->previous = shape;
    space->root.next = shape;
    shape->minimum[0] = shape->minimum[1] = shape->maximum[0] = shape->maximum[1] = -9999999.0f;
    shape->locks=0;shape->contactCount=0;shape->pairCount=0;shape->dirty=0;
    return shape;
}

CollisionShape* collisionDynamicShapeInitialize(CollisionSpace* space, CollisionShape* shape, int32_t id,
                                               int8_t kind, const void* resourceData)
{
    collisionShapeInitialize(space, shape, id, kind);
    ++space->dynamicCount;
    if (space->peakDynamicCount < space->dynamicCount) space->peakDynamicCount = space->dynamicCount;
    shape->resourceData = resourceData;
    shape->active = 1;
    shape->body = NULL;
    shape->prepareOwner = NULL;
    shape->bodyMode = 0;
    return shape;
}

void collisionSpaceUpdateWidth(CollisionSpace* space, const CollisionShape* shape, float width)
{
    const float previous = shape->maximum[0] - shape->minimum[0];
    if (width == previous) return;
    if (previous < width && space->maximumWidth < width) {
        space->maximumWidth = width;
        return;
    }
    if (width < previous && previous == space->maximumWidth) {
        float maximum = 0.0f;
        for (const CollisionShape* item = space->root.next; item != &space->root; item = item->next) {
            if (item != shape) {
                const float candidate = item->maximum[0] - item->minimum[0];
                if (maximum < candidate) maximum = candidate;
            }
        }
        space->maximumWidth = maximum;
    }
}

void collisionShapeSetBounds(CollisionSpace* space, CollisionShape* shape, const float minimum[2], const float maximum[2])
{
    collisionSpaceUpdateWidth(space, shape, maximum[0] - minimum[0]);
    const float previousMaximum = shape->maximum[0];
    memcpy(shape->minimum, minimum, sizeof(shape->minimum));
    memcpy(shape->maximum, maximum, sizeof(shape->maximum));
    if (previousMaximum == maximum[0]) return;
    while (shape->previous != &space->root && collisionShapeCompare(shape->previous, shape)) {
        CollisionShape* previous = shape->previous;
        shape->previous->next = shape->next;
        shape->next->previous = shape->previous;
        previous->previous->next = shape;
        shape->previous = previous->previous;
        shape->next = previous;
        previous->previous = shape;
    }
    while (shape->next != &space->root && collisionShapeCompare(shape, shape->next)) {
        CollisionShape* next = shape->next;
        shape->previous->next = shape->next;
        shape->next->previous = shape->previous;
        next->next->previous = shape;
        shape->next = next->next;
        shape->previous = next;
        next->next = shape;
    }
}

int32_t collisionSpaceOverlaps(const CollisionSpace* space, const float minimum[2], const float maximum[2])
{
    for (const CollisionShape* shape = space->root.next; shape != &space->root; shape = shape->next)
        if (vectorBoundsOverlaps2(shape->minimum, shape->maximum, minimum, maximum)
            && (shape->kind == 1 || shape->kind == 2)) return 1;
    return 0;
}

void collisionShapeComputeLocalBounds(CollisionShape* shape)
{
    float radius = 0.0f, radialRadius = 0.0f, maxZ = 0.0f, minZ = 0.0f;
    float minimum[3] = {0.0f, 0.0f, 0.0f}, maximum[3] = {0.0f, 0.0f, 0.0f};
    for (int index = 0; index < shape->geometry->vertexCount; ++index) {
        const float* point = shape->geometry->vertices[index].vector;
        const float x = point[0] * point[0], y = point[1] * point[1];
        const float xy = x + y, z = point[2] * point[2];
        const float radialLength = sqrtf(xy);
        const float length = sqrtf(xy + z);
        if (radius < length) radius = length;
        if (radialRadius < radialLength) radialRadius = radialLength;
        if (maxZ < point[2]) maxZ = point[2];
        else if (point[2] < minZ) minZ = point[2];
        for (int lane = 0; lane < 3; ++lane) {
            if (maximum[lane] < point[lane]) maximum[lane] = point[lane];
            else if (point[lane] < minimum[lane]) minimum[lane] = point[lane];
        }
    }
    shape->negativeExtentZ = 0.05f - minZ;
    shape->positiveExtentZ = maxZ + 0.05f;
    shape->radialRadius = radialRadius + 0.05f;
    shape->originRadius = radius;
    memcpy(shape->localMinimum, minimum, sizeof(minimum));
    memcpy(shape->localMaximum, maximum, sizeof(maximum));
}

void collisionShapeUpdateBounds(CollisionSpace* space, CollisionShape* shape)
{
    const float* position = positionOf(shape);
    const float radius = shape->radialRadius;
    // PAL1D72F0..1D7368 publishes the EE-rounded extents. Keep the same
    // bounds as the original moving body at float exponent boundaries.
    const float minimum[2] = {bScalarAdd(position[0], -radius), bScalarAdd(position[1], -radius)};
    const float maximum[2] = {bScalarAdd(position[0], radius), bScalarAdd(position[1], radius)};
    collisionShapeSetBounds(space, shape, minimum, maximum);
}

void collisionShapeCapture(CollisionShape* shape, float timestep)
{
    memcpy(shape->previousFrame, frameOf(shape), sizeof(shape->previousFrame));
    memcpy(shape->previousPosition, positionOf(shape), sizeof(shape->previousPosition));
    memcpy(shape->previousVelocity, velocityOf(shape), sizeof(shape->previousVelocity));
    shape->previousPosition[3]=1.0f;
    shape->previousVelocity[3]=0.0f;
    shape->previousTime = timestep;
}

void collisionShapeInterpolatePose(const CollisionShape* shape, float position[4], float frame[16], float rewind)
{
    const float* currentPosition = positionOf(shape);
    const float* currentFrame = frameOf(shape);
    if (shape->previousTime < 0.000001f) {
        memcpy(position, currentPosition, 3 * sizeof(float));
        position[3]=1.0f;
        memcpy(frame, currentFrame, 16 * sizeof(float));
        return;
    }
    const float time = shape->previousTime - rewind;
    const float fraction = finiteRatio(time, shape->previousTime);
    for (int lane = 0; lane < 3; ++lane) {
        const float delta = currentPosition[lane] - shape->previousPosition[lane];
        const float scaled = delta * fraction;
        position[lane] = scaled + shape->previousPosition[lane];
    }
    position[3]=1.0f;
    for (int lane = 0; lane < 16; ++lane) {
        const float delta = currentFrame[lane] - shape->previousFrame[lane];
        const float scaled = delta * fraction;
        frame[lane] = shape->previousFrame[lane] + scaled;
    }
}

void collisionShapeInterpolateVelocity(const CollisionShape* shape, float velocity[4], float rewind)
{
    const float* current = velocityOf(shape);
    velocity[3]=0.0f;
    if (shape->previousTime < 0.000001f) { memcpy(velocity, current, 3 * sizeof(float)); return; }
    const float time = shape->previousTime - rewind;
    const float fraction = finiteRatio(time, shape->previousTime);
    for (int lane = 0; lane < 3; ++lane) {
        const float delta = current[lane] - shape->previousVelocity[lane];
        const float scaled = delta * fraction;
        velocity[lane] = scaled + shape->previousVelocity[lane];
    }
}

void collisionShapeApplyStep(CollisionShape* shape, float rewind)
{
    float position[4], frame[16], velocity[4];
    collisionShapeInterpolatePose(shape, position, frame, rewind);
    collisionShapeInterpolateVelocity(shape, velocity, rewind);
    for (int lane = 0; lane < 3; ++lane) velocity[lane] = velocity[lane] * shape->body->mass;
    memcpy(shape->body->motion.position, position, sizeof(position));
    memcpy(shape->body->motion.orientation, frame, sizeof(frame));
    memcpy(shape->body->motion.linearMomentum, velocity, sizeof(velocity));
}

void collisionShapeFindRange(const CollisionSpace* space, const CollisionShape* shape,
                             CollisionShape** before, CollisionShape** after, float margin)
{
    CollisionShape* first = shape->previous;
    const float minimum = shape->minimum[0] - margin;
    if (first != &space->root && minimum <= first->maximum[0]) {
        do { first = first->previous; } while (first != &space->root && minimum <= first->maximum[0]);
    }
    *before = first;
    CollisionShape* last = shape->next;
    const float maximum = shape->maximum[0] + margin;
    if (last != &space->root && last->minimum[0] <= maximum) {
        do { last = last->next; } while (last != &space->root && last->minimum[0] <= maximum);
    }
    *after = last;
}

int32_t collisionShapeCrossesPlane(const CollisionShape* shape, const float normal[3], float offset)
{
    const float* frame = frameOf(shape);
    const float a = frame[8] * normal[0], b = frame[9] * normal[1], c = frame[10] * normal[2];
    const float axisDot = (a + b) + c;
    const float square = axisDot * axisDot;
    const float sideways = sqrtf(fabsf(1.0f - square));
    const float* position = positionOf(shape);
    const float x = position[0] * normal[0], y = position[1] * normal[1], z = position[2] * normal[2];
    const float distance = ((x + y) + z) - offset;
    float extent = shape->negativeExtentZ;
    if (axisDot * distance < 0.0f) extent = shape->positiveExtentZ;
    const float first = fabsf(axisDot) * extent, second = sideways * shape->radialRadius;
    return fabsf(distance) < first + second;
}

float collisionShapeImpulseEnergy(const CollisionShape* shape, const float impulse[4], const float lever[4])
{
    const float after = rigidBodyImpulseEnergy(shape->body, impulse, lever);
    const float before = rigidBodyKineticEnergy(shape->body);
    return after - before;
}

void collisionShapeStorePosition(CollisionShape* shape, const float position[4])
{
    memcpy(positionOf(shape), position, 3 * sizeof(float));
    positionOf(shape)[3]=1.0f;
}

void collisionSystemRemoveImpact(CollisionSystem* system, CollisionPair* pair)
{
    if (!pair->impact) return;
    --pair->first->shape->contactCount;
    --pair->second->shape->contactCount;
    collisionImpactDispose(system,pair->impact);
    pair->impact=NULL;
}

const CollisionSolverTuning collisionSolverDefaultTuning={
    0.05f,0.3f,1.0f,0.005f,0.1f,0.01f,0.15f,0.000001f,
    0.7692307829856873f,0.4f,0.4f,0.3f,0.1f,0.3f,0.1f,
    {-5.000100135803223f,0.0f}
};

static const float zero[4]={0,0,0,0};
static const float identity[16]={1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1};
static const CarCollisionPolicy unboundCarPolicy={1,1};

static void changePairMask(CollisionSystem* system, const CollisionShape* first,
                            const CollisionShape* second, int present)
{
    const size_t bit=static_cast<size_t>(first->id)*system->space->ids.size+second->id;
    const uint8_t mask=(uint8_t)(1u<<(bit&7));
    if (present) system->space->pairBits[bit>>3]|=mask;
    else system->space->pairBits[bit>>3]&=(uint8_t)~mask;
}

void collisionSystemInitialize(CollisionSystem* system, CollisionSpace* space,
                               CollisionPair* pairs, size_t pairCapacity,
                               CollisionQueuedContact* contacts, size_t contactCapacity,
                               CollisionImpact* impacts, size_t impactCapacity,
                               const CollisionSolverTuning* tuning)
{
    *system=CollisionSystem{};
    memset(pairs,0,pairCapacity*sizeof(*pairs));
    memset(contacts,0,contactCapacity*sizeof(*contacts));
    memset(impacts,0,impactCapacity*sizeof(*impacts));
    system->space=space;
    system->participants.assign(space->ids.size,nullptr);space->collisionSystem=system;
    system->pairs=pairs;system->pairCapacity=pairCapacity;
    system->contacts=contacts;system->contactCapacity=contactCapacity;
    system->impacts=impacts;system->impactCapacity=impactCapacity;
    system->tuning=tuning ? tuning : &collisionSolverDefaultTuning;
    system->pairRoot.next=system->pairRoot.previous=&system->pairRoot;
    system->contactRoot.next=system->contactRoot.previous=&system->contactRoot;
}

void collisionSystemBindWorld(CollisionSystem* system, World* world)
{
    system->world=world;
    system->randomState=&world->simulationRandomState;
}

CollisionSystemResult collisionCarShapeInitialize(CollisionSystem* system, CollisionShape* shape,
                                                   CarCollisionState* collision, VehicleState* state,
                                                   CollisionGeometry* geometry, TerrainSurface* terrain)
{
    if (!state->position || !geometry || !terrain) return COLLISION_SYSTEM_MISSING_OWNER;
    const int32_t id=collisionIdAcquire(&system->space->ids);
    if (id<0) return COLLISION_SYSTEM_PARTICIPANT_CAPACITY;
    collisionDynamicShapeInitialize(system->space,shape,id,0,terrain);
    shape->geometry=geometry;
    shape->vehicle.position=state->position;
    shape->vehicle.velocity=state->velocity;
    shape->vehicle.orientation=state->orientation;
    shape->dirty=1;
    collision->shape=shape;
    collision->collisionTicks=collision->suppressedCollisionTicks=
        collision->lastCollisionTimeTicks=system->nowTicks;
    collision->policy=&system->carPolicy;
    collisionShapeComputeLocalBounds(shape);
    // This constructor has bound a VehicleState, before any RigidBody can
    // be attached. Capture that actual owner directly; the polymorphic
    // capture path is used after the shape has entered the simulation.
    memcpy(shape->previousFrame,state->orientation,sizeof(shape->previousFrame));
    memcpy(shape->previousPosition,state->position,sizeof(shape->previousPosition));
    memcpy(shape->previousVelocity,state->velocity,sizeof(shape->previousVelocity));
    shape->previousTime=0.0f;
    collisionShapeUpdateBounds(system->space,shape);
    return COLLISION_SYSTEM_OK;
}

CollisionSystemResult collisionSystemBind(CollisionSystem* system, CollisionParticipant* participant)
{
    const int32_t id=participant->shape->id;
    if (id<0 || id>=system->space->ids.size) return COLLISION_SYSTEM_PARTICIPANT_CAPACITY;
    if (participant->movement) {
        if (!participant->movement->initialized || participant->movement->result!=CAR_MOVEMENT_OK)
            return COLLISION_SYSTEM_MISSING_OWNER;
        participant->carState=carMovementOwnerMotion(participant->movement)->collision;
        if (!participant->carState) return COLLISION_SYSTEM_MISSING_OWNER;
        carMovementBindCollision(participant->movement,system,participant);
    }
    system->participants[id]=participant;
    if (participant->carState) {
        participant->carState->shape=participant->shape;
        participant->carState->policy=&system->carPolicy;
    }
    collisionParticipantRefresh(participant);
    return COLLISION_SYSTEM_OK;
}

int32_t collisionParticipantEligible(const CollisionSystem* system, const CollisionParticipant* participant)
{
    (void)system;
    return participant->movement ? carCollisionAllowsControl(participant->carState) : collisionShapeAllowsContact(participant->shape);
}

int32_t collisionParticipantSuppressesResponse(const CollisionSystem* system, const CollisionParticipant* participant)
{
    if (participant->movement) {
        const CarMotionState* state=carMovementOwnerMotion(participant->movement);
        return carMotionWindowActive(state,system->nowTicks) || carMotionTransitionFlag(state)!=0;
    }
    return participant->breakable && participant->breakable->responseSuppressed!=0;
}

int32_t collisionParticipantMovable(const CollisionParticipant* participant)
{
    if (participant->breakable) return participant->breakable->activationImpulse==0.0f;
    return participant->shape->active!=0;
}

void collisionParticipantPrepare(CollisionParticipant* participant)
{
    if (participant->movement) carMovementPrepareCollision(participant->movement);
    else if (participant->breakable) collisionBreakablePrepare(participant->breakable);
}

void collisionParticipantNotify(CollisionParticipant* participant, CollisionParticipant* other)
{
    if (!participant->movement) return;
    carMovementNotifyCollision(participant->movement,other ? other->movement : NULL);
    if (participant->movement->result!=CAR_MOVEMENT_OK) {
        participant->movement->collisionSystem->result=COLLISION_SYSTEM_OWNER_FAILURE;
        return;
    }
    collisionParticipantRefresh(participant);
    participant->shape->dirty=1;
}

void collisionParticipantCapture(CollisionSystem* system, CollisionParticipant* participant, float rewind)
{
    if (!participant->shape->active) return;
    if (participant->movement) {
        collisionShapeCapture(participant->shape,rewind);
        const float captured=carMovementCapture(participant->movement,rewind);
        if (captured<rewind) {
            collisionParticipantNotify(participant,NULL);
            carMovementCapture(participant->movement,rewind-captured);
        }
        collisionShapeUpdateBounds(system->space,participant->shape);
        if (participant->movement->result!=CAR_MOVEMENT_OK) system->result=COLLISION_SYSTEM_OWNER_FAILURE;
    } else if (participant->breakable) {
        ChopperMunition* actor=participant->breakable->munition;
        if (actor) {
            ChopperMunitionRegistry* registry=actor->registry;
            chopperMunitionAdvance(actor,rewind);
            if (registry->result!=WORLD_SERVICES_OK) system->result=COLLISION_SYSTEM_OWNER_FAILURE;
        } else collisionBreakableAdvance(system,participant->breakable,rewind);
    }
}

void collisionParticipantApplyStep(CollisionParticipant* participant, float rewind)
{
    if (participant->breakable && participant->breakable->munition)
        chopperMunitionApplyStep(participant->breakable->munition,rewind);
    else collisionShapeApplyStep(participant->shape,rewind);
}

void collisionParticipantVelocity(const CollisionParticipant* participant, float linear[4], float angular[4])
{
    if (participant->shape->active) collisionShapeCopyVelocityPair(participant->shape,linear,angular);
    else {memcpy(linear,zero,sizeof(zero));memcpy(angular,zero,sizeof(zero));}
}

float collisionParticipantInverseMass(const CollisionSystem* system, const CollisionParticipant* participant)
{
    if (!participant->shape->active || !participant->shape->body) return 0.0f;
    if (participant->breakable && participant->breakable->activationImpulse!=0.0f) return 0.0f;
    const float inverseMass=participant->shape->body->inverseMass;
    return participant->movement ? minimumFinite(inverseMass,system->tuning->heavyBodyInverseMassLimit) : inverseMass;
}

void collisionParticipantInverseInertia(const CollisionSystem* system, const CollisionParticipant* participant,
                                       float inertia[16])
{
    if (!participant->shape->active || (participant->breakable && participant->breakable->activationImpulse!=0.0f)) {
        memset(inertia,0,16*sizeof(float));
        return;
    }
    memcpy(inertia,participant->shape->body->inverseInertia,16*sizeof(float));
    if (participant->movement)
        for (int lane=0;lane<12;++lane) inertia[lane]=inertia[lane]*system->tuning->carInertiaScale;
}

void collisionParticipantApplyImpulse(const CollisionSystem* system, CollisionParticipant* participant,
                                     const float impulse[4], const float lever[4])
{
    if (participant->movement) {
        RigidBody* body=participant->shape->body;
        float scale=1.0f;
        if (system->tuning->heavyBodyInverseMassLimit<body->inverseMass)
            scale=system->tuning->heavyBodyInverseMassLimit/body->inverseMass;
        float scaledImpulse[4]={};
        for (int lane=0;lane<3;++lane) scaledImpulse[lane]=impulse[lane]*scale;
        rigidBodyApplyScaledAngularImpulse(body,scaledImpulse,lever,system->tuning->carAngularImpulseScale);
        collisionCarRecordImpact(participant,scaledImpulse,lever);
    } else if (participant->breakable) {
        ChopperMunition* actor=participant->breakable->munition;
        if (actor && actor->kind==CHOPPER_MUNITION_ROCKET) chopperRocketApplyImpulse(actor);
        else if (actor && actor->kind==CHOPPER_MUNITION_SPIKE_BOMB) chopperSpikeApplyImpulse(actor);
        else if (participant->breakable->simulating)
            rigidBodyApplyImpulse(&participant->breakable->body,impulse,lever);
    }
}

float collisionParticipantFriction(const CollisionSystem* system, const CollisionParticipant* participant)
{
    if (participant->breakable) return participant->breakable->definition->friction;
    return participant->movement ? system->tuning->carFriction : system->tuning->staticFriction;
}

float collisionParticipantRestitution(const CollisionSystem* system, const CollisionParticipant* participant)
{
    if (participant->breakable) return participant->breakable->definition->restitution;
    return participant->movement ? system->tuning->carRestitution : system->tuning->staticRestitution;
}

float collisionParticipantImpulseFraction(const CollisionParticipant* participant,
                                          const float impulse[4], const float lever[4])
{
    if (participant->breakable) {
        ChopperMunition* actor=participant->breakable->munition;
        if (actor && actor->kind==CHOPPER_MUNITION_ROCKET) return chopperRocketImpulseFraction(actor);
        if (actor && actor->kind==CHOPPER_MUNITION_SPIKE_BOMB) return chopperSpikeImpulseFraction(actor);
        return collisionBreakableImpulseFraction(participant->breakable,impulse,lever);
    }
    return 1.0f;
}

static CollisionPair* collisionPairAllocateRetained(CollisionSystem* system,CollisionParticipant* first,CollisionParticipant* second)
{
    if((first->shape->kind==3 && first->polygon && !first->polygon->encoded &&
        first->importedTerrainOwner && first->importedTerrainOwner!=second->shape) ||
       (second->shape->kind==3 && second->polygon && !second->polygon->encoded &&
        second->importedTerrainOwner && second->importedTerrainOwner!=first->shape))return NULL;
    CollisionPair* pair=nullptr;
    for(size_t slot=0;slot<system->pairCapacity;++slot)if(!system->pairs[slot].occupied){pair=&system->pairs[slot];break;}
    auto** tail=&system->pairBlocks;
    while(!pair && *tail) {
        for(auto& slot:(*tail)->slots)if(!slot.occupied){pair=&slot;break;}
        tail=&(*tail)->next;
    }
    if(!pair && system->space->importedStorage) {
        auto* block=new(std::nothrow) CollisionPairBlock{};
        if(block){*tail=block;system->pairExtraCapacity+=std::size(block->slots);pair=&block->slots[0];}
    }
    if(!pair){system->result=COLLISION_SYSTEM_PAIR_CAPACITY;return nullptr;}
    memset(pair,0,sizeof(*pair));
    collisionWitnessInitialize(&pair->witness,first->shape->geometry,second->shape->geometry);
    pair->first=first;pair->second=second;pair->occupied=1;
    pair->next=&system->pairRoot;pair->previous=system->pairRoot.previous;
    pair->previous->next=pair;system->pairRoot.previous=pair;
    changePairMask(system,first->shape,second->shape,1);
    changePairMask(system,second->shape,first->shape,1);
    ++first->shape->pairCount;++second->shape->pairCount;
    return pair;
}

CollisionPair* collisionPairCreate(CollisionSystem* system,CollisionParticipant* first,CollisionParticipant* second)
{
    if(!importedTerrainPairAllows(first,second))return nullptr;
    return collisionPairAllocateRetained(system,first,second);
}

void collisionPairDestroy(CollisionSystem* system, CollisionPair* pair)
{
    collisionSystemRemoveImpact(system,pair);
    pair->previous->next=pair->next;pair->next->previous=pair->previous;
    --pair->first->shape->pairCount;--pair->second->shape->pairCount;
    changePairMask(system,pair->first->shape,pair->second->shape,0);
    changePairMask(system,pair->second->shape,pair->first->shape,0);
    CollisionParticipant* owners[2]={pair->first,pair->second};
    for (int side=0;side<2;++side) if (owners[side]->polygon && !owners[side]->shape->pairCount) {
        for (size_t index=0;index<collisionSystemTerrainSlotCount(system);++index) {
            auto* terrain=collisionSystemTerrainSlot(system,index);
            if (&terrain->participant==owners[side])collisionTerrainShapeDispose(system,terrain);
        }
    }
    pair->occupied=0;
}

int32_t collisionPairObsolete(const CollisionSystem* system, const CollisionPair* pair)
{
    if(!importedTerrainPairAllows(pair->first,pair->second))return 1;
    if (pair->impact) return 0;
    const CollisionShape* first=pair->first->shape;
    const CollisionShape* second=pair->second->shape;
    if (!collisionShapesOverlap(first,second,0.0f)) return 1;
    if (!first->dirty && !second->dirty) return 1;
    return !collisionParticipantEligible(system,pair->first) || !collisionParticipantEligible(system,pair->second);
}

void collisionPairQueueContact(CollisionSystem* system, CollisionPair* pair)
{
    if(!importedTerrainPairAllows(pair->first,pair->second))return;
    if (!collisionParticipantEligible(system,pair->first) || !collisionParticipantEligible(system,pair->second)) return;
    CollisionShape* first=pair->first->shape;
    CollisionShape* second=pair->second->shape;
    if ((first->kind==0 && !pair->first->carState) ||
        (second->kind==0 && !pair->second->carState)) {
        system->result=COLLISION_SYSTEM_MISSING_OWNER;
        return;
    }
    const float* firstFrame=first->active ? frameOf(first) : identity;
    const float* secondFrame=second->active ? frameOf(second) : identity;
    const float* firstPosition=first->active ? positionOf(first) : zero;
    const float* secondPosition=second->active ? positionOf(second) : zero;
    if (collisionWitnessQuery(&pair->witness,firstFrame,firstPosition,secondFrame,secondPosition,system->randomState)!=2) return;
    // PAL1D6744/1D6754 bypasses suppression for either static participant.
    // A suppressed moving car must still resolve contacts with the track.
    if (first->active && second->active &&
        (collisionParticipantSuppressesResponse(system,pair->first) || collisionParticipantSuppressesResponse(system,pair->second))) {
        if (first->kind==0) pair->first->carState->suppressedCollisionTicks=system->nowTicks;
        if (second->kind==0) pair->second->carState->suppressedCollisionTicks=system->nowTicks;
        return;
    }
    CollisionParticipant* owners[2]={pair->first,pair->second};
    for (int side=0;side<2;++side) if (owners[side]->shape->kind==0) {
        if (collisionParticipantYawSensitive(owners[1-side]))
            owners[side]->carState->lastCollisionTimeTicks=system->nowTicks;
        owners[side]->carState->collisionTicks=system->nowTicks;
    }
    CollisionQueuedContact* contact=nullptr;
    for(size_t slot=0;slot<system->contactCapacity;++slot)if(!system->contacts[slot].occupied){contact=&system->contacts[slot];break;}
    auto** tail=&system->contactBlocks;
    while(!contact && *tail) {
        for(auto& slot:(*tail)->slots)if(!slot.occupied){contact=&slot;break;}
        tail=&(*tail)->next;
    }
    if(!contact && system->space->importedStorage) {
        auto* block=new(std::nothrow) CollisionContactBlock{};
        if(block){*tail=block;system->contactExtraCapacity+=std::size(block->slots);contact=&block->slots[0];}
    }
    if(!contact){system->result=COLLISION_SYSTEM_CONTACT_CAPACITY;return;}
    contact->view.first=first;contact->view.second=second;contact->pair=pair;
    contact->view.time=collisionContactFindTime(system,contact);
    contact->createdFrame=system->frame;contact->occupied=1;
    CollisionQueuedContact* next=system->contactRoot.next;
    while (next!=&system->contactRoot && collisionContactOrder(&contact->view,&next->view,&system->tuning->contactOrder)) next=next->next;
    contact->next=next;contact->previous=next->previous;
    next->previous->next=contact;next->previous=contact;
}

CollisionImpact* collisionPairImpact(CollisionSystem* system, CollisionPair* pair, const float point[4])
{
    if (!pair->impact) {
        CollisionImpact* available=nullptr;
        for (size_t slot=0;slot<system->impactCapacity;++slot)
            if (!system->impacts[slot].occupied) {available=&system->impacts[slot];break;}
        CollisionImpactBlock** nextBlock=&system->impactBlocks;
        while (!available && *nextBlock) {
            for (auto& impact:(*nextBlock)->impacts)
                if (!impact.occupied) {available=&impact;break;}
            nextBlock=&(*nextBlock)->next;
        }
        if (!available) {
            auto* block=new (std::nothrow) CollisionImpactBlock{};
            if (!block) {system->result=COLLISION_SYSTEM_IMPACT_CAPACITY;return NULL;}
            *nextBlock=block;
            available=&block->impacts[0];
        }
        pair->impact=available;
        collisionImpactInitialize(system,pair->impact,pair,point);
        ++pair->first->shape->contactCount;++pair->second->shape->contactCount;
    }
    return pair->impact;
}

static bool importedSweptBounds(const CollisionShape* shape,float minimum[3],float maximum[3]);

void collisionSystemFindPairs(CollisionSystem* system, CollisionParticipant* participant)
{
    if (!collisionParticipantEligible(system,participant)) return;
    collisionSystemFindTerrainPairs(system,participant);
    CollisionShape* shape=participant->shape;
    CollisionShape* before=shape->previous;
    CollisionShape* after=shape->next;
    const CollisionShape* root=&system->space->root;
    while (before!=root && shape->minimum[0]<=before->maximum[0]) before=before->previous;
    const float limit=shape->maximum[0]+system->space->maximumWidth;
    while (after!=root && after->maximum[0]<=limit) after=after->next;
    CollisionShape* other=before==root ? system->space->root.next : before->next;
    while (other!=after) {
        CollisionShape* next=other->next;
        if (other!=shape && collisionShapesOverlap(shape,other,0.0f)
                && !collisionPairMask(system->space,shape,other)) {
            CollisionParticipant* partner=collisionObjectParticipant(system,other);
            if (partner && collisionParticipantEligible(system,partner)) {
                if (other->kind==2) {
                    const auto* placement=partner->placement;
                    if(placement && placement->sourcePlacementOrientation) {
                        float minimum[3],maximum[3];
                        if(!importedSweptBounds(shape,minimum,maximum) ||
                           placement->staticMaximumZ<minimum[2] || maximum[2]<placement->staticMinimumZ) {
                            other=next;
                            continue;
                        }
                    }
                    partner=collisionBreakablePromote(system,partner);
                }
                if (partner && collisionShapesOverlap(shape,partner->shape,0.0f))
                    collisionPairCreate(system,participant,partner);
            }
        }
        if (system->result!=COLLISION_SYSTEM_OK) return;
        other=next;
    }
}

void collisionSystemDispose(CollisionSystem* system)
{
    while (system->contactRoot.next!=&system->contactRoot) collisionSystemDetachContact(system->contactRoot.next);
    while (system->pairRoot.next!=&system->pairRoot) collisionPairDestroy(system,system->pairRoot.next);
    // All source impact destructors have run before their pool storage dies.
    while (system->impactBlocks) {
        auto* block=system->impactBlocks;
        system->impactBlocks=block->next;
        delete block;
    }
    if (system->objects) {
        CollisionObjectRegistry* registry=system->objects;
        // Concrete munitions embed their own physical base, outside the
        // generic32-slot pool. The actual collision ID map sees both owners.
        for (size_t id=0;id<system->participants.size();++id) {
            CollisionParticipant* participant=system->participants[id];
            if (participant && participant->breakable)
                collisionBreakableDestroy(system,participant->breakable);
        }
        for (size_t i=0;i<registry->placementCount;++i) {
            CollisionPlacedObject* placement=&registry->placements[i];
            if (placement->occupied) {
                placement->shape.previous->next=placement->shape.next;
                placement->shape.next->previous=placement->shape.previous;
                placement->shape.next=placement->shape.previous=NULL;
                --system->space->shapeCount;
            }
            placement->occupied=0;placement->activeObject=NULL;
        }
        if (registry->effectCount) memset(registry->effects,0,registry->effectCount*sizeof(*registry->effects));
        registry->effectCount=0;
        collisionObjectRegistryDisposeStorage(registry);
    }
    for (size_t i=0;i<collisionSystemTerrainSlotCount(system);++i) {
        auto* terrain=collisionSystemTerrainSlot(system,i);
        if(terrain->occupied)collisionTerrainShapeDispose(system,terrain);
    }
    while(system->terrainBlocks){auto* block=system->terrainBlocks;system->terrainBlocks=block->next;delete block;}
    while(system->pairBlocks){auto* block=system->pairBlocks;system->pairBlocks=block->next;delete block;}
    while(system->contactBlocks){auto* block=system->contactBlocks;system->contactBlocks=block->next;delete block;}
    system->terrainExtraCapacity=system->pairExtraCapacity=system->contactExtraCapacity=0;
    CollisionShape* shape=system->space->root.next;
    while (shape!=&system->space->root) {
        CollisionShape* next=shape->next;
        CollisionParticipant* participant=collisionObjectParticipant(system,shape);
        if (participant) {
            if (participant->movement) carMovementBindCollision(participant->movement,NULL,NULL);
            if (participant->carState) participant->carState->policy=&unboundCarPolicy;
        }
        if (shape->id>=0) {
            collisionIdRelease(&system->space->ids,shape->id);
            system->space->byId[shape->id]=NULL;system->participants[shape->id]=NULL;
        }
        --system->space->shapeCount;
        if (shape->active) --system->space->dynamicCount;
        shape->body=NULL;shape->prepareOwner=NULL;shape->bodyMode=0;
        shape->geometry=NULL;shape->resourceData=NULL;
        memset(&shape->vehicle,0,sizeof(shape->vehicle));
        shape->active=shape->dirty=0;
        shape->next=shape->previous=NULL;
        shape=next;
    }
    system->space->root.next=system->space->root.previous=&system->space->root;
    system->space->maximumWidth=0.0f;
    system->space->collisionSystem=nullptr;
    system->world=NULL;system->randomState=NULL;system->objects=NULL;
    system->terrainEffects=NULL;
    system->terrainShapes=NULL;system->terrainCapacity=0;
}

const CollisionImpact* collisionShapeContactAt(const CollisionSystem* system,
                                              const CollisionShape* shape,int32_t index)
{
    if (index >= shape->contactCount) return NULL;
    int32_t current=0;
    for (const CollisionPair* pair=system->pairRoot.next;pair!=&system->pairRoot;pair=pair->next) {
        if (pair->impact && (pair->first->shape==shape || pair->second->shape==shape)) {
            if (current==index) return pair->impact;
            ++current;
        }
    }
    return NULL;
}

static const float origin[4]={0,0,0,0};

CollisionSystemResult collisionTerrainShapeInitialize(CollisionSystem* system,
                                                       CollisionTerrainShape* terrain,
                                                       TerrainTopology* topology,
                                                       TerrainPolygon* polygon, int32_t id)
{
    if (!system || !system->space || !terrain || !topology || !polygon || !polygon->encoded)
        return COLLISION_SYSTEM_MISSING_OWNER;
    // Both the ordinary terrain broadphase and replay restoration create
    // static bodies. Never overwrite another live shape during restoration.
    if (id < 0 || id >= system->space->ids.size || system->space->byId[id] || system->participants[id])
        return COLLISION_SYSTEM_PARTICIPANT_CAPACITY;
    memset(terrain,0,sizeof(*terrain));
    terrain->topology=topology;
    terrain->polygon=terrainTopologyAcquire(topology,polygon->encoded);
    if (!terrain->polygon) {
        // collisionSystemFindTerrainPairs has already reserved the ID. The
        // decoded-polygon cache can be exhausted on wide, busy tracks; an
        // unsuccessful static body must not consume one of the 206 IDs.
        collisionIdRelease(&system->space->ids,id);
        return terrainCapacityFailure(system,"polygon_cache",nullptr,topology,topology->cacheCapacity+1,topology->cacheCapacity);
    }
    collisionShapeInitialize(system->space,&terrain->shape,id,3);
    collisionGeometryBind(&terrain->geometry,terrain->vertices,4,terrain->edges,4,
                           terrain->faces,2,terrain->planes,32);
    collisionGeometryFromTerrainPolygon(&terrain->geometry,terrain->polygon,origin);
    terrain->shape.geometry=&terrain->geometry;
    terrain->shape.vehicle.position=(float*)origin;
    terrain->shape.vehicle.velocity=(float*)origin;
    terrain->shape.vehicle.orientation=(float*)identity;
    terrain->shape.resourceData=terrain->polygon;
    terrain->shape.active=0;
    terrain->participant.shape=&terrain->shape;
    terrain->participant.polygon=terrain->polygon;
    terrain->occupied=1;
    collisionShapeSetBounds(system->space,&terrain->shape,terrain->polygon->minimum,terrain->polygon->maximum);
    const CollisionSystemResult result=collisionSystemBind(system,&terrain->participant);
    if (result!=COLLISION_SYSTEM_OK) {
        // Roll back the list insertion, topology reference, participant slot
        // and ID as one failed construction (the success path is unchanged).
        collisionTerrainShapeDispose(system,terrain);
    }
    return result;
}

void collisionTerrainShapeDispose(CollisionSystem* system, CollisionTerrainShape* terrain)
{
    CollisionShape* shape=&terrain->shape;
    // Imported finite receivers are temporary broadphase owners. Retire
    // their width through the same existing operation as a Car destructor,
    // before unlinking the shape; otherwise a departed wide receiver leaves
    // an ever-retained search range. The original stock path is unchanged.
    if(system->space->importedStorage)collisionSpaceUpdateWidth(system->space,shape,0.0f);
    shape->previous->next=shape->next;
    shape->next->previous=shape->previous;
    collisionIdRelease(&system->space->ids,shape->id);
    system->space->byId[shape->id]=NULL;
    system->participants[shape->id]=NULL;
    --system->space->shapeCount;
    if(!terrain->importedOwner && !terrain->participant.importedFiniteFace)terrainTopologyRelease(terrain->topology,terrain->polygon);
    terrain->occupied=0;
}

static bool importedSweptBounds(const CollisionShape* shape,float minimum[3],float maximum[3])
{
    if(!shape || !shape->geometry || shape->geometry->vertexCount<=0)return false;
    for(int a=0;a<3;++a){minimum[a]=INFINITY;maximum[a]=-INFINITY;}
    const float* frames[2]={frameOf(shape),shape->previousFrame};
    const float* positions[2]={positionOf(shape),shape->previousPosition};
    const int samples=shape->previousPosition[3]==1.0f?2:1;
    for(int sample=0;sample<samples;++sample)for(int i=0;i<shape->geometry->vertexCount;++i) {
        const auto* v=shape->geometry->vertices[i].vector;const auto* m=frames[sample];
        for(int a=0;a<3;++a) {
            const float p=((m[a]*v[0]+m[4+a]*v[1])+m[8+a]*v[2])+positions[sample][a];
            if(!std::isfinite(p))return false;
            minimum[a]=std::min(minimum[a],p);maximum[a]=std::max(maximum[a],p);
        }
    }
    return true;
}

static CollisionSystemResult importedTerrainInitialize(CollisionSystem* system,CollisionTerrainShape* terrain,
    TerrainTopology* topology,const TerrainPolygon& polygon,CollisionShape* owner,uint32_t edgeIndex,int32_t id,
    const TerrainImportedFiniteFace* finiteFace=nullptr)
{
    if(id<0 || id>=system->space->ids.size || system->space->byId[id])return COLLISION_SYSTEM_PARTICIPANT_CAPACITY;
    *terrain={};terrain->topology=topology;terrain->importedOwner=owner;terrain->importedEdgeIndex=edgeIndex;
    terrain->importedPolygon=polygon;terrain->polygon=&terrain->importedPolygon;
    collisionShapeInitialize(system->space,&terrain->shape,id,3);
    collisionGeometryBind(&terrain->geometry,terrain->vertices,4,terrain->edges,4,terrain->faces,2,terrain->planes,32);
    collisionGeometryFromTerrainPolygon(&terrain->geometry,terrain->polygon,origin);
    terrain->shape.geometry=&terrain->geometry;terrain->shape.vehicle.position=(float*)origin;
    terrain->shape.vehicle.velocity=(float*)origin;terrain->shape.vehicle.orientation=(float*)identity;
    terrain->shape.resourceData=terrain->polygon;terrain->shape.active=0;
    terrain->participant.shape=&terrain->shape;terrain->participant.polygon=terrain->polygon;
    terrain->participant.importedTerrainOwner=owner;terrain->participant.importedFiniteFace=finiteFace;
    terrain->participant.importedFiniteTopology=finiteFace?topology:nullptr;terrain->occupied=1;
    collisionShapeSetBounds(system->space,&terrain->shape,polygon.minimum,polygon.maximum);
    const auto result=collisionSystemBind(system,&terrain->participant);
    if(result!=COLLISION_SYSTEM_OK)collisionTerrainShapeDispose(system,terrain);
    return result;
}

static void importedTerrainRetire(CollisionSystem* system,CollisionTerrainShape* terrain)
{
    for(auto* pair=system->pairRoot.next;pair!=&system->pairRoot;) {
        auto* next=pair->next;
        if(pair->first==&terrain->participant || pair->second==&terrain->participant)collisionPairDestroy(system,pair);
        pair=next;
    }
    if(terrain->occupied)collisionTerrainShapeDispose(system,terrain);
}

void collisionSystemPrepareImportedTerrain(CollisionSystem* system)
{
    if(!system || !system->space)return;
    for(size_t i=0;i<collisionSystemTerrainSlotCount(system);++i) {
        auto& terrain=*collisionSystemTerrainSlot(system,i);if(!terrain.occupied || !terrain.importedOwner)continue;
        if(system->contactRoot.next!=&system->contactRoot){system->result=COLLISION_SYSTEM_OWNER_FAILURE;return;}
        float minimum[3],maximum[3];TerrainPolygon clipped{};
        if(!importedSweptBounds(terrain.importedOwner,minimum,maximum) ||
           !terrainImportedEdgeClip(&terrain.topology->importedEdges[terrain.importedEdgeIndex],minimum[2],maximum[2],&clipped)) {
            importedTerrainRetire(system,&terrain);continue;
        }
        const auto* owner=system->participants[terrain.importedOwner->id];
        const auto& edge=terrain.topology->importedEdges[terrain.importedEdgeIndex];
        if(!owner || owner->shape!=terrain.importedOwner || !owner->terrain ||
            (terrain.topology->nativePreparedInputVersion>=51u &&
             (owner->terrain->topology!=terrain.topology ||
              (owner->terrain->importedGroundLayer && (edge.sourceFlags&15u) &&
               owner->terrain->importedGroundLayer!=(edge.sourceFlags&15u)))) ||
            !terrainImportedBoundaryEdgeAllows(owner->terrain,&edge,minimum,maximum)) {
            importedTerrainRetire(system,&terrain);continue;
        }
        if(clipped.vertices[0][2]==terrain.importedPolygon.vertices[0][2] &&
           clipped.vertices[2][2]==terrain.importedPolygon.vertices[2][2])continue;
        // The prior queue is empty. This per-body geometry stays at the same
        // address, and no old feature witness survives its clipped Z change.
        terrain.importedPolygon=clipped;
        collisionGeometryFromTerrainPolygon(&terrain.geometry,terrain.polygon,origin);
        for(auto* pair=system->pairRoot.next;pair!=&system->pairRoot;pair=pair->next)
            if(pair->first==&terrain.participant || pair->second==&terrain.participant)
                collisionWitnessInitialize(&pair->witness,pair->first->shape->geometry,pair->second->shape->geometry);
    }
}

static void findImportedTerrainPairs(CollisionSystem* system,CollisionParticipant* participant)
{
    auto* surface=participant->terrain;auto* topology=surface->topology;
    if(!topology->importedEdgeCount)return;
    float minimum[3],maximum[3];
    if(!importedSweptBounds(participant->shape,minimum,maximum)){system->result=COLLISION_SYSTEM_MISSING_OWNER;return;}
    if(surface->topology->importedBoundaryOrderCount && surface->importedBoundaryOrdinal<0)
        terrainImportedBoundaryUpdate(surface,positionOf(participant->shape),surface->importedBoundaryForward!=0);
    const auto count=terrainImportedEdgesCollect(topology,minimum,maximum,nullptr,0);
    std::vector<uint32_t> indices(count);
    if(terrainImportedEdgesCollect(topology,minimum,maximum,indices.data(),indices.size())!=count) {
        system->result=COLLISION_SYSTEM_OWNER_FAILURE;return;
    }
    const uint32_t layer=surface->importedGroundLayer;
    for(const auto index:indices) {
        const auto& edge=topology->importedEdges[index];if(layer && (edge.sourceFlags&15u) && layer!=(edge.sourceFlags&15u))continue;
        if(!terrainImportedBoundaryEdgeAllows(surface,&edge,minimum,maximum))continue;
        bool exists=false;for(size_t slot=0;slot<collisionSystemTerrainSlotCount(system);++slot) {
            const auto& t=*collisionSystemTerrainSlot(system,slot);
            if(!t.occupied || t.participant.importedFiniteFace || t.importedOwner!=participant->shape)continue;
            if(t.importedEdgeIndex==index){exists=true;break;}
            // Adjacent source compartments can author the same wall. Keep
            // every ownership record, but admit its identical physical plane
            // only once for this body after all source activation tests.
            const auto& previous=topology->importedEdges[t.importedEdgeIndex];
            if(previous.materialIndex==edge.materialIndex &&
                std::equal(previous.first,previous.first+3,edge.first) &&
                std::equal(previous.second,previous.second+3,edge.second) &&
                std::equal(previous.inward,previous.inward+3,edge.inward)){exists=true;break;}
        }
        if(exists)continue;
        const auto* position=positionOf(participant->shape);
        const float now=(position[0]-edge.first[0])*edge.inward[0]+(position[1]-edge.first[1])*edge.inward[1];
        const float before=participant->shape->previousPosition[3]==1.0f?
            (participant->shape->previousPosition[0]-edge.first[0])*edge.inward[0]+(participant->shape->previousPosition[1]-edge.first[1])*edge.inward[1]:now;
        if(now<0.0f && before<0.0f)continue; // Directed source boundary: entry from outside is permitted.
        TerrainPolygon clipped{};if(!terrainImportedEdgeClip(&edge,minimum[2],maximum[2],&clipped))continue;
        if(!collisionShapeCrossesPlane(participant->shape,clipped.plane,clipped.plane[3]))continue;
        auto* terrain=freeTerrainSlot(system);
        if(!terrain){terrainCapacityFailure(system,"imported_edges",participant->shape,topology,collisionSystemTerrainSlotCount(system)+1,collisionSystemTerrainSlotCount(system));return;}
        const auto id=collisionIdAcquire(&system->space->ids);
        if(id<0){system->result=COLLISION_SYSTEM_PARTICIPANT_CAPACITY;return;}
        const auto result=importedTerrainInitialize(system,terrain,topology,clipped,participant->shape,index,id);
        if(result!=COLLISION_SYSTEM_OK){system->result=result;return;}
        if(!collisionPairCreate(system,participant,&terrain->participant))return;
    }
}

static void findImportedFiniteTerrainPairs(CollisionSystem* system,CollisionParticipant* participant)
{
    auto* surface=participant->terrain;auto* topology=surface->topology;
    if(!topology->importedFiniteFaceCount)return;
    float minimum[3],maximum[3];
    if(!importedSweptBounds(participant->shape,minimum,maximum)){system->result=COLLISION_SYSTEM_MISSING_OWNER;return;}
    const auto count=terrainImportedFiniteFacesCollect(topology,minimum,maximum,nullptr,0);
    std::vector<uint32_t> indices(count);
    if(terrainImportedFiniteFacesCollect(topology,minimum,maximum,indices.data(),indices.size())!=count) {
        system->result=COLLISION_SYSTEM_OWNER_FAILURE;return;
    }
    for(const auto index:indices) {
        const auto& face=topology->importedFiniteFaces[index];
        if(!terrainImportedFiniteFaceAllows(surface,&face,minimum,maximum) ||
            !collisionShapeCrossesPlane(participant->shape,face.polygon.plane,face.polygon.plane[3]))continue;
        CollisionTerrainShape* terrain=nullptr;
        for(size_t slot=0;slot<collisionSystemTerrainSlotCount(system);++slot) {
            auto& candidate=*collisionSystemTerrainSlot(system,slot);
            if(candidate.occupied && candidate.participant.importedFiniteFace==&face && candidate.topology==topology) {
                terrain=&candidate;break;
            }
        }
        if(!terrain) {
            terrain=freeTerrainSlot(system);
            if(!terrain){terrainCapacityFailure(system,"imported_finite_faces",participant->shape,topology,collisionSystemTerrainSlotCount(system)+1,collisionSystemTerrainSlotCount(system));return;}
            const auto id=collisionIdAcquire(&system->space->ids);
            if(id<0){system->result=COLLISION_SYSTEM_PARTICIPANT_CAPACITY;return;}
            const auto result=importedTerrainInitialize(system,terrain,topology,face.polygon,nullptr,kImportedFiniteFaceTag|index,id,&face);
            if(result!=COLLISION_SYSTEM_OK){system->result=result;return;}
            terrain->participant.importedFiniteFace=&face;terrain->participant.importedFiniteTopology=topology;
        }
        if(!collisionPairMask(system->space,participant->shape,&terrain->shape) &&
            !collisionPairCreate(system,participant,&terrain->participant))return;
    }
}

void collisionSystemFindTerrainPairs(CollisionSystem* system, CollisionParticipant* participant)
{
    if (!participant->terrain) return;
    TerrainPolygon* nativeCandidates[48];
    std::vector<TerrainPolygon*> importedCandidates;
    size_t count=0;
    TerrainSurface* surface=participant->terrain;
    const bool imported=surface->topology->importedGroundCount!=0;
    if(imported){collisionSystemEnableImportedStorage(system);importedCandidates.reserve(surface->polygonCount);}
    CollisionShape* shape=participant->shape;
    for (size_t index=0;index<surface->polygonCount;++index) {
        TerrainPolygon* polygon=surface->polygons[index];
        if(!terrainImportedLayerAllows(surface,polygon))continue;
        // The original candidate predicate is (not resident && XY overlap &&
        // crosses plane). Only check the resident terrain owner for polygons
        // inside the moving shape's XY interval. On wide tracks this avoids
        // scanning the fixed terrain cache for every distant polygon, while
        // preserving the source's polygon order. Only imported meshes use
        // a growable candidate list; stock retains its first48 selection.
        if (!vectorBoundsOverlaps2(shape->minimum,shape->maximum,polygon->minimum,polygon->maximum)) continue;
        int exists=0;
        for (size_t current=0;current<collisionSystemTerrainSlotCount(system);++current) {
            const auto* slot=collisionSystemTerrainSlot(system,current);
            if(slot->occupied && slot->polygon==polygon)exists=1;
        }
        if (exists) continue;
        if (!collisionShapeCrossesPlane(shape,polygon->plane,polygon->plane[3])) continue;
        if(imported){importedCandidates.push_back(polygon);++count;}
        else if (count<48) nativeCandidates[count++]=polygon;
    }
    auto** candidates=imported?importedCandidates.data():nativeCandidates;
    /* Cache allocation order is not resource order. Match the source's stable
     * encoded-polygon ordering before creating native owners. */
    for (size_t i=1;i<count;++i) {
        TerrainPolygon* value=candidates[i];
        size_t j=i;
        while (j && value->encoded<candidates[j-1]->encoded) {candidates[j]=candidates[j-1];--j;}
        candidates[j]=value;
    }
    for (size_t i=0;i<count;++i) {
        auto* terrain=freeTerrainSlot(system);
        if (!terrain) {terrainCapacityFailure(system,"ground_shapes",shape,surface->topology,collisionSystemTerrainSlotCount(system)+1,collisionSystemTerrainSlotCount(system));return;}
        const int32_t id=collisionIdAcquire(&system->space->ids);
        if (id<0) {system->result=COLLISION_SYSTEM_PARTICIPANT_CAPACITY;return;}
        const CollisionSystemResult result=collisionTerrainShapeInitialize(system,terrain,
                                                                           surface->topology,candidates[i],id);
        if (result!=COLLISION_SYSTEM_OK) {system->result=result;return;}
    }
    findImportedTerrainPairs(system,participant);
    if(system->result==COLLISION_SYSTEM_OK)findImportedFiniteTerrainPairs(system,participant);
}

#include "indep/inc/CarInfo.hpp"
#include "indep/inc/Ecstasy.hpp"
#include "indep/inc/Flags.hpp"
#include "indep/inc/Timer.hpp"
#include "bware/inc/bWare.hpp"
#include <cstdio>
#include <string>

namespace hp2 {
CarCollisionBody::CarCollisionBody(CollisionSystem& system,Car& car,VehicleState& vehicle,
    TerrainSurface& terrain,const CarDefinition& type,CollisionResource* const* resources,
    std::size_t count,const GameTime& clock):system_(system),car_(car)
{
    // PAL1D7E48 uses the same CarState pose and terrain owner. Source kind0
    // selects a car; a successful constructor is never a standalone box.
    Require(system.space && vehicle.position==car.position && (resources || !count),
        "Car collision construction has mismatched world/position owners");
    auto& space=*system.space;
    const auto id=collisionIdAcquire(&space.ids);
    Require(id>=0,"Car collision ID pool exhausted");
    collisionDynamicShapeInitialize(&space,&shape_,id,0,&terrain);
    ++space.carCount;if (space.peakCarCount<space.carCount)space.peakCarCount=space.carCount;
    shape_.userData=&car;
    shape_.vehicle={vehicle.position,vehicle.velocity,vehicle.orientation};
    // PAL1D7EB8/1D7EC0 publishes the moving-car broadphase flag here.
    // Kinematic and Mellow movers retain it; only PhysicsCar's rest logic
    // subsequently clears it. Without this initial value an AI car cannot
    // discover its terrain/wall pairs until another body hits it first.
    shape_.dirty=1;
    state_.shape=&shape_;state_.policy=&system.carPolicy;
    state_.collisionTicks=state_.suppressedCollisionTicks=
        state_.lastCollisionTimeTicks=clock.worldTimer;
    std::snprintf(shape_.label,sizeof(shape_.label),"Car%d",static_cast<int>(car.driverNumber));
    try {
        // PAL1D7F14 selects CarTypeInfo+20 for the authored hull, matching
        // shared NFS Edition geometry instead of the variant's reward name.
        const auto name=type.baseName+"_CV";
        if (auto* resource=FindPipelinePolyhedron(resources,count,hashString(name.c_str()),type.centerOfMass.data()))
            shape_.geometry=&resource->Geometry();
        else {
            // These are the six actual PAL GP9134..9148 constants. The
            // missing-resource branch really allocates this primitive.
            fallback_=std::make_unique<CollisionBox>();
            float maximum[3]={2.1649999618530273f,0.9710000157356262f,0.6240000128746033f};
            float minimum[3]={-2.2170000076293945f,-0.9710000157356262f,-0.20000000298023224f};
            if(type.originalModelCode<0 && type.bodyCategory==2 && IsRestoredTrafficModel(type.modelCode) &&
                (applicationNativeGameplay.restoreCutTraffic || applicationNativeGameplay.trafficVehicles)) {
                // Explicit PC restored-content adaptation, not a PAL branch:
                // these optional unused traffic bodies have no authored CV.
                // Keep the existing native box, but size it from the retained
                // source body instead of the unrelated sports-car primitive.
                Require(system.world,"Restored traffic collision has no canonical World resource owner");
                const auto* render=WorldCarBindings(*system.world).render;
                Require(render && render->resources,"Restored traffic collision has no canonical model registry");
                EditorMarkerModel body{};
                struct ReleaseBody {EditorMarkerModel& model;~ReleaseBody(){editorMarkerModelDispose(&model);}} release{body};
                const auto key=hashString((type.baseName+"_A").c_str());
                editorMarkerModelInitialize(&body,&render->resources->Models(),key);
                Require(body.solid && body.key==key && body.solid->geometry,
                    "Restored traffic collision has no loaded source body solid");
                // Body rendering/culling uses these eSolid bounds directly;
                // its separate pivot is not applied to the body mesh. Apply
                // the same COM translation as an authored CV's Recenter.
                editorMarkerModelBounds(&body,minimum,maximum);
                for(unsigned axis=0;axis<3;++axis) {
                    Require(isfinite(minimum[axis]) && isfinite(maximum[axis]) && minimum[axis]<maximum[axis] &&
                        isfinite(type.centerOfMass[axis]),"Restored traffic body bounds are invalid");
                    minimum[axis]-=type.centerOfMass[axis];maximum[axis]-=type.centerOfMass[axis];
                }
            }
            collisionBoxInitialize(fallback_.get(),maximum,minimum);
            shape_.geometry=&fallback_->geometry;
        }
        collisionShapeComputeLocalBounds(&shape_);
        collisionShapeUpdateBounds(&space,&shape_);
    } catch (...) {
        shape_.previous->next=shape_.next;shape_.next->previous=shape_.previous;
        space.byId[id]=nullptr;collisionIdRelease(&space.ids,id);
        --space.carCount;--space.dynamicCount;--space.shapeCount;throw;
    }
}

CarCollisionBody::~CarCollisionBody()
{
    // PAL1D7FA0 and its actual DynamicCollisionBody/CollisionBody cleanup:
    // owned fallback only, broad-phase width/list, all pairs, and the ID.
    auto& space=*system_.space;
    --space.carCount;
    collisionSpaceUpdateWidth(&space,&shape_,0.0f);
    shape_.previous->next=shape_.next;shape_.next->previous=shape_.previous;
    for (auto* pair=system_.pairRoot.next;pair!=&system_.pairRoot;) {
        auto* next=pair->next;
        if (pair->first->shape==&shape_ || pair->second->shape==&shape_)collisionPairDestroy(&system_,pair);
        pair=next;
    }
    collisionQueueRemoveShape(&system_,&shape_);
    if (shape_.id>=0) {
        space.byId[shape_.id]=nullptr;system_.participants[shape_.id]=nullptr;
        collisionIdRelease(&space.ids,shape_.id);
    }
    --space.dynamicCount;--space.shapeCount;
}
} // namespace hp2

#include "indep/inc/Replay.hpp"

// PAL1D6A98..1D6B4C. Locks and dirty share the original packed byte;
// shape identity is verification-only and does not get restored from IDs.
void collisionShapeSnapshot(CollisionShape* shape,ReplaySnapshot* snapshot)
{
    if (!shape || !snapshot) {if(snapshot)snapshot->result=REPLAY_SNAPSHOT_INVALID_BINDING;return;}
    if(shape->id>=COLLISION_ID_COUNT && (snapshot->wireFormat!=REPLAY_SNAPSHOT_NATIVE || snapshot->nativeStateVersion<18)) {
        snapshot->result=REPLAY_SNAPSHOT_NONCANONICAL_EXTENSION;return;
    }
    uint8_t flags=static_cast<uint8_t>(shape->locks+(static_cast<uint8_t>(shape->dirty)<<4));
    replaySnapshotMoveData(snapshot,&flags,1,1,0);
    if (snapshot->restoring && snapshot->result==REPLAY_SNAPSHOT_OK) {
        shape->locks=flags&15u;shape->dirty=static_cast<int8_t>(flags>>4);
    }
    replaySnapshotVerifyData(snapshot,&shape->id,2,2,1);
    replaySnapshotVerifyData(snapshot,&shape->kind,1,1,1);
    replaySnapshotVerifyData(snapshot,&shape->active,1,1,1);
}

// PAL1D7050..1D7158. The terrain interest cache is retired in both real
// capture and restore; transient swept poses are recomputed by the next step.
void collisionDynamicShapeSnapshot(CollisionParticipant* participant,ReplaySnapshot* snapshot)
{
    if (!snapshot)return;
    if (!participant || !participant->shape || !participant->terrain) {
        snapshot->result=REPLAY_SNAPSHOT_INVALID_BINDING;return;
    }
    auto& shape=*participant->shape;
    replaySnapshotBeginSection(snapshot,&shape,"DynamicCollisionBody");
    collisionShapeSnapshot(&shape,snapshot);
    replaySnapshotMoveInteger(snapshot,&shape.bodyMode,1);
    if(snapshot->recording || snapshot->restoring) {
        // Native cache invalidation must not erase the authored PC contact
        // layer: it separates stacked roads even when lastGround is retired.
        auto& surface=*participant->terrain;
        auto importedLayer=surface.importedGroundLayer;
        auto boundaryOrdinal=surface.importedBoundaryOrdinal;
        auto boundaryForward=surface.importedBoundaryForward;
        terrainSurfaceReset(&surface);
        if(snapshot->wireFormat==REPLAY_SNAPSHOT_NATIVE && snapshot->nativeStateVersion>=15 &&
            surface.topology && surface.topology->importedGroundCount) {
            replaySnapshotMoveUnsigned(snapshot,&importedLayer,1);
            if(importedLayer>15u)snapshot->result=REPLAY_SNAPSHOT_NONCANONICAL_EXTENSION;
            if(snapshot->result==REPLAY_SNAPSHOT_OK)surface.importedGroundLayer=importedLayer;
        } else if(snapshot->recording)surface.importedGroundLayer=importedLayer;
        if(snapshot->wireFormat==REPLAY_SNAPSHOT_NATIVE && snapshot->nativeStateVersion>=16 &&
            surface.topology && surface.topology->importedBoundaryOrderCount) {
            replaySnapshotMoveInteger(snapshot,&boundaryOrdinal,2);
            replaySnapshotMoveUnsigned(snapshot,&boundaryForward,1);
            if(boundaryOrdinal< -1 || (boundaryOrdinal>=0 && static_cast<size_t>(boundaryOrdinal)>=surface.topology->importedBoundaryOrderCount) ||
                boundaryForward>1u)snapshot->result=REPLAY_SNAPSHOT_NONCANONICAL_EXTENSION;
            if(snapshot->result==REPLAY_SNAPSHOT_OK){surface.importedBoundaryOrdinal=boundaryOrdinal;surface.importedBoundaryForward=boundaryForward;}
        } else if(snapshot->recording){surface.importedBoundaryOrdinal=boundaryOrdinal;surface.importedBoundaryForward=boundaryForward;}
    }
    replaySnapshotVerifyData(snapshot,&shape.negativeExtentZ,4,-1,0);
    replaySnapshotVerifyData(snapshot,&shape.positiveExtentZ,4,-1,0);
    replaySnapshotVerifyData(snapshot,&shape.radialRadius,4,-1,0);
    replaySnapshotVerifyData(snapshot,shape.localMinimum,12,-1,0);
    replaySnapshotVerifyData(snapshot,shape.localMaximum,12,-1,0);
    if(snapshot->recording || snapshot->restoring) {
        shape.previousTime=0.0f;
        memset(shape.previousFrame,0,sizeof(shape.previousFrame));
        memset(shape.previousPosition,0,sizeof(shape.previousPosition));
        memset(shape.previousVelocity,0,sizeof(shape.previousVelocity));
    }
    replaySnapshotEndSection(snapshot);
}

// PAL1D8058..1D8134. The actual CarMovement owns the physics objects that
// SetupPhysicsPointers1D8138 rebinds; no second RigidBody is allocated here.
void collisionCarSnapshot(CollisionSystem* system,CarCollisionState* car,ReplaySnapshot* snapshot)
{
    if(!snapshot)return;
    if(!system || !system->space || !car || !car->shape || car->shape->id<0 ||
        car->shape->id>=system->space->ids.size) {snapshot->result=REPLAY_SNAPSHOT_INVALID_BINDING;return;}
    auto* participant=system->participants[car->shape->id];
    if(!participant || participant->shape!=car->shape || participant->carState!=car || !participant->movement ||
        !participant->movement->bindings.owner) {snapshot->result=REPLAY_SNAPSHOT_INVALID_BINDING;return;}
    auto& shape=*car->shape;auto& movement=*participant->movement;
    replaySnapshotBeginSection(snapshot,car,"CarCollisionBody");
    collisionDynamicShapeSnapshot(participant,snapshot);
    int8_t driver=static_cast<int8_t>(movement.bindings.owner->driverNumber);
    replaySnapshotVerifyData(snapshot,&driver,1,1,1);
    if(snapshot->restoring && snapshot->result==REPLAY_SNAPSHOT_OK) {
        shape.body=nullptr;shape.prepareOwner=nullptr;
        if(shape.bodyMode && (movement.mode==1 || movement.mode==4)) {
            shape.body=carMovementCollisionBody(&movement);
            shape.prepareOwner=movement.mode==1 && movement.physics ? static_cast<void*>(&movement.physics->components) :
                movement.mode==4 && movement.mellow ? static_cast<void*>(&movement.mellow->components) : nullptr;
            if(!shape.body || !shape.prepareOwner)snapshot->result=REPLAY_SNAPSHOT_INVALID_BINDING;
        }
    }
    if((snapshot->recording || snapshot->restoring) && snapshot->result==REPLAY_SNAPSHOT_OK)
        collisionShapeUpdateBounds(system->space,&shape);
    replaySnapshotVerifyData(snapshot,shape.minimum,8,-1,0);
    replaySnapshotVerifyData(snapshot,shape.maximum,8,-1,0);
    replaySnapshotMoveInteger(snapshot,&car->collisionTicks,4);
    replaySnapshotMoveInteger(snapshot,&car->suppressedCollisionTicks,4);
    replaySnapshotMoveInteger(snapshot,&car->lastCollisionTimeTicks,4);
    replaySnapshotEndSection(snapshot);
}

// PAL1D6E70..1D6EE8 verifies the actual broadphase ordering. It is not a
// second shape serializer, and ordinary capture/restore adds no ID bytes.
void collisionBodiesSnapshotEverything(CollisionSpace* space,ReplaySnapshot* snapshot)
{
    if(!snapshot)return;
    if(!space) {snapshot->result=REPLAY_SNAPSHOT_INVALID_BINDING;return;}
    replaySnapshotBeginSection(snapshot,nullptr,"AllCollisionBodies");
    for(auto* shape=space->root.next;shape!=&space->root;shape=shape->next) {
        uint16_t id=static_cast<uint16_t>(shape->id);
        replaySnapshotVerifyData(snapshot,&id,2,2,0);
    }
    replaySnapshotEndSection(snapshot);
}

// PAL1D6848..1D688C: the original witness destructor also retires its live
// impact/audio and zero-reference track polygon. Keep that exact owner path.
void collisionEliminateAllWitnesses(CollisionSystem* system)
{
    while(system->pairRoot.next!=&system->pairRoot)
        collisionPairDestroy(system,system->pairRoot.next);
}

// PAL1D6168..1D6208 restores the real Collision owner only when its stream
// presence byte is set. A restored collision is born without a sound point.
void collisionPairSnapshot(CollisionSystem* system,CollisionPair* pair,ReplaySnapshot* snapshot)
{
    if(!snapshot)return;
    if(!system || !pair || !pair->occupied) {snapshot->result=REPLAY_SNAPSHOT_INVALID_BINDING;return;}
    replaySnapshotBeginSection(snapshot,pair,"CollisionBodyWitness");
    collisionWitnessSnapshot(&pair->witness,snapshot);
    int8_t hasImpact=pair->impact!=nullptr;
    replaySnapshotMoveData(snapshot,&hasImpact,1,1,1);
    if(hasImpact && snapshot->result==REPLAY_SNAPSHOT_OK) {
        if(snapshot->restoring && !collisionPairImpact(system,pair,nullptr))
            snapshot->result=REPLAY_SNAPSHOT_INVALID_BINDING;
        if(pair->impact)collisionImpactSnapshot(pair->impact,snapshot);
        else snapshot->result=REPLAY_SNAPSHOT_INVALID_BINDING;
    }
    replaySnapshotEndSection(snapshot);
}

// PAL1D6208..1D6380. Source IDs resolve through the one CollisionSpace;
// transient native slot positions and pointer widths are never serialized.
void collisionWitnessesSnapshotEverything(CollisionSystem* system,ReplaySnapshot* snapshot)
{
    if(!snapshot)return;
    if(!system || !system->space) {snapshot->result=REPLAY_SNAPSHOT_INVALID_BINDING;return;}
    replaySnapshotBeginSection(snapshot,nullptr,"AllCollisionBodyWitnesses");
    int32_t count=0;
    if(!snapshot->restoring)
        for(auto* pair=system->pairRoot.next;pair!=&system->pairRoot;pair=pair->next)++count;
    if(count>32767 || (count>256 && (snapshot->wireFormat!=REPLAY_SNAPSHOT_NATIVE || snapshot->nativeStateVersion<18))) {
        snapshot->result=REPLAY_SNAPSHOT_NONCANONICAL_EXTENSION;replaySnapshotEndSection(snapshot);return;
    }
    replaySnapshotMoveInteger(snapshot,&count,2);
    if(snapshot->restoring) {
        if(count<0 || count>32767 ||
           (count>256 && (snapshot->wireFormat!=REPLAY_SNAPSHOT_NATIVE || snapshot->nativeStateVersion<18)) ||
           (static_cast<size_t>(count)>collisionSystemPairSlotCount(system) &&
           (!system->space->importedStorage || snapshot->wireFormat!=REPLAY_SNAPSHOT_NATIVE || snapshot->nativeStateVersion<18)))
            snapshot->result=REPLAY_SNAPSHOT_INVALID_TRANSFER;
        for(int32_t index=0;index<count && snapshot->result==REPLAY_SNAPSHOT_OK;++index) {
            int32_t first=-1,second=-1;
            replaySnapshotMoveInteger(snapshot,&first,2);replaySnapshotMoveInteger(snapshot,&second,2);
            if(snapshot->result!=REPLAY_SNAPSHOT_OK)break;
            if(first<0 || second<0 || first>=system->space->ids.size || second>=system->space->ids.size || first==second ||
                ((first>=COLLISION_ID_COUNT || second>=COLLISION_ID_COUNT) &&
                    (snapshot->wireFormat!=REPLAY_SNAPSHOT_NATIVE || snapshot->nativeStateVersion<18)) ||
                !system->participants[first] || !system->participants[second] ||
                collisionPairMask(system->space,system->participants[first]->shape,system->participants[second]->shape)) {
                snapshot->result=REPLAY_SNAPSHOT_INVALID_TRANSFER;break;
            }
            auto* firstOwner=system->participants[first];auto* secondOwner=system->participants[second];
            const auto* finite=firstOwner->importedFiniteFace?firstOwner:secondOwner->importedFiniteFace?secondOwner:nullptr;
            if(finite) {
                const auto* moving=finite==firstOwner?secondOwner:firstOwner;
                if(snapshot->wireFormat!=REPLAY_SNAPSHOT_NATIVE || snapshot->nativeStateVersion<17 ||
                    moving->importedFiniteFace || !moving->shape->active || !moving->terrain ||
                    moving->terrain->topology!=finite->importedFiniteTopology) {
                    snapshot->result=REPLAY_SNAPSHOT_INVALID_TRANSFER;break;
                }
            }
            // A native snapshot deliberately invalidates previous swept poses.
            // Restore the saved canonical witness by identity; live admission
            // and retirement resume at the next ordinary collision step.
            auto* pair=finite?collisionPairAllocateRetained(system,firstOwner,secondOwner):collisionPairCreate(system,firstOwner,secondOwner);
            if(!pair) {snapshot->result=REPLAY_SNAPSHOT_INVALID_BINDING;break;}
            collisionPairSnapshot(system,pair,snapshot);
        }
    } else {
        for(auto* pair=system->pairRoot.next;pair!=&system->pairRoot;pair=pair->next) {
            int32_t first=pair->first->shape->id,second=pair->second->shape->id;
            replaySnapshotMoveInteger(snapshot,&first,2);replaySnapshotMoveInteger(snapshot,&second,2);
            collisionPairSnapshot(system,pair,snapshot);
        }
    }
    replaySnapshotEndSection(snapshot);
}

// PAL1D8918..1D8980, including StaticCollisionBody's real base tail1D8760.
void collisionTerrainShapeSnapshot(CollisionTerrainShape* terrain,ReplaySnapshot* snapshot)
{
    if(!snapshot)return;
    if(!terrain || !terrain->occupied) {snapshot->result=REPLAY_SNAPSHOT_INVALID_BINDING;return;}
    replaySnapshotBeginSection(snapshot,terrain,"TrackPolygonCollisionBody");
    collisionShapeSnapshot(&terrain->shape,snapshot);
    replaySnapshotVerifyData(snapshot,terrain->shape.minimum,8,-1,0);
    replaySnapshotVerifyData(snapshot,terrain->shape.maximum,8,-1,0);
    replaySnapshotEndSection(snapshot);
}

// PAL1D8980..1D8B14. Encoded polygon indices select authored topology. The
// 0xFFFF sentinel terminates the stream; live terrain slots are not disk data.
void collisionTerrainSnapshotEverything(CollisionSystem* system,TerrainTopology* topology,ReplaySnapshot* snapshot)
{
    if(!snapshot)return;
    if(!system || !system->space || !topology || (!topology->polygons && topology->polygonCount)) {
        snapshot->result=REPLAY_SNAPSHOT_INVALID_BINDING;return;
    }
    replaySnapshotBeginSection(snapshot,nullptr,"AllTrackPolygonCollisionBodies");
    int32_t count=0;
    for(size_t index=0;index<collisionSystemTerrainSlotCount(system);++index)if(collisionSystemTerrainSlot(system,index)->occupied)++count;
    const bool expandedWire=snapshot->wireFormat==REPLAY_SNAPSHOT_NATIVE && snapshot->nativeStateVersion>=18;
    if(count>32767 || (count>160 && !expandedWire)) {
        snapshot->result=REPLAY_SNAPSHOT_NONCANONICAL_EXTENSION;replaySnapshotEndSection(snapshot);return;
    }
    if(topology->importedGroundCount)collisionSystemEnableImportedStorage(system);
    replaySnapshotVerifyData(snapshot,&count,4,4,1);
    if(snapshot->restoring) {
        for(;;) {
            uint16_t polygonIndex=0xffff;
            replaySnapshotMoveData(snapshot,&polygonIndex,2,2,0);
            if(snapshot->result!=REPLAY_SNAPSHOT_OK || polygonIndex==0xffff)break;
            uint16_t id=0xffff;
            replaySnapshotMoveData(snapshot,&id,2,2,0);
            if(snapshot->result!=REPLAY_SNAPSHOT_OK)break;
            if(polygonIndex>=topology->polygonCount || (id>=COLLISION_ID_COUNT && !expandedWire) ||
               !collisionSpaceEnsureIdCapacity(system->space,static_cast<int32_t>(id)+1) || system->space->byId[id]) {
                snapshot->result=REPLAY_SNAPSHOT_INVALID_TRANSFER;break;
            }
            auto* terrain=freeTerrainSlot(system);
            if(!terrain) {snapshot->result=REPLAY_SNAPSHOT_INVALID_BINDING;break;}
            auto* polygon=terrainTopologyAcquire(topology,&topology->polygons[polygonIndex]);
            if(!polygon) {snapshot->result=REPLAY_SNAPSHOT_INVALID_BINDING;break;}
            // Borrow the real decoded cache entry while the existing original
            // constructor acquires its own lasting reference, then release ours.
            const auto result=collisionTerrainShapeInitialize(system,terrain,topology,polygon,id);
            terrainTopologyRelease(topology,polygon);
            if(result!=COLLISION_SYSTEM_OK) {snapshot->result=REPLAY_SNAPSHOT_INVALID_BINDING;break;}
            collisionTerrainShapeSnapshot(terrain,snapshot);
        }
    } else {
        for(auto* shape=system->space->root.next;shape!=&system->space->root;shape=shape->next) {
            if(shape->kind!=3)continue;
            CollisionTerrainShape* terrain=nullptr;
            for(size_t index=0;index<collisionSystemTerrainSlotCount(system);++index) {
                auto* candidate=collisionSystemTerrainSlot(system,index);
                if(candidate->occupied && &candidate->shape==shape)terrain=candidate;
            }
            if(!terrain || terrain->topology!=topology || !terrain->polygon) {
                snapshot->result=REPLAY_SNAPSHOT_INVALID_BINDING;break;
            }
            if(terrain->importedOwner || terrain->participant.importedFiniteFace)continue;
            const auto index=terrain->polygon->encoded-topology->polygons;
            if(index<0 || static_cast<size_t>(index)>=topology->polygonCount || index>=0xffff) {
                snapshot->result=REPLAY_SNAPSHOT_INVALID_TRANSFER;break;
            }
            uint16_t polygonIndex=static_cast<uint16_t>(index),id=static_cast<uint16_t>(shape->id);
            replaySnapshotMoveData(snapshot,&polygonIndex,2,2,0);replaySnapshotMoveData(snapshot,&id,2,2,0);
            collisionTerrainShapeSnapshot(terrain,snapshot);
        }
        uint16_t end=0xffff;replaySnapshotMoveData(snapshot,&end,2,2,0);
    }
    if(topology->importedEdgeCount && snapshot->result==REPLAY_SNAPSHOT_OK) {
        // Imported clips are explicit per-body state, never encoded-polygon
        // pointer differences. This extension is absent from retail tracks.
        int32_t importedCount=0;
        if(!snapshot->restoring)for(size_t i=0;i<collisionSystemTerrainSlotCount(system);++i) {
            const auto* candidate=collisionSystemTerrainSlot(system,i);
            if(candidate->occupied && (candidate->importedOwner || candidate->participant.importedFiniteFace))++importedCount;
        }
        replaySnapshotMoveInteger(snapshot,&importedCount,2);
        if(importedCount<0 || importedCount>32767 || (importedCount>160 && !expandedWire) ||
           (static_cast<size_t>(importedCount)>collisionSystemTerrainSlotCount(system) && !expandedWire)) {
            snapshot->result=REPLAY_SNAPSHOT_INVALID_TRANSFER;
        } else for(int32_t n=0;n<importedCount && snapshot->result==REPLAY_SNAPSHOT_OK;++n) {
            CollisionTerrainShape* terrain=nullptr;
            if(!snapshot->restoring) {
                int32_t seen=0;for(size_t i=0;i<collisionSystemTerrainSlotCount(system);++i) {
                    auto& t=*collisionSystemTerrainSlot(system,i);if(t.occupied && (t.importedOwner || t.participant.importedFiniteFace) && seen++==n){terrain=&t;break;}
                }
            }
            const bool finite=terrain && terrain->participant.importedFiniteFace;
            if(finite && (snapshot->wireFormat!=REPLAY_SNAPSHOT_NATIVE || snapshot->nativeStateVersion<17)){snapshot->result=REPLAY_SNAPSHOT_NONCANONICAL_EXTENSION;break;}
            int32_t owner=finite?-1:terrain?terrain->importedOwner->id:0,id=terrain?terrain->shape.id:0;
            uint32_t edge=terrain?terrain->importedEdgeIndex:0;
            float low=terrain?terrain->importedPolygon.vertices[0][2]:0,high=terrain?terrain->importedPolygon.vertices[2][2]:0;
            replaySnapshotMoveInteger(snapshot,&owner,2);replaySnapshotMoveInteger(snapshot,&id,2);
            replaySnapshotMoveData(snapshot,&edge,4,4,0);replaySnapshotMoveData(snapshot,&low,4,4,0);replaySnapshotMoveData(snapshot,&high,4,4,0);
            if(snapshot->restoring && snapshot->result==REPLAY_SNAPSHOT_OK) {
                const bool tagged=(edge&kImportedFiniteFaceTag)!=0;const auto faceIndex=edge&~kImportedFiniteFaceTag;
                if(id<0 || (id>=COLLISION_ID_COUNT && !expandedWire) ||
                    !collisionSpaceEnsureIdCapacity(system->space,id+1) || system->space->byId[id] ||
                    (tagged?(snapshot->nativeStateVersion<17 || owner!=-1 || faceIndex>=topology->importedFiniteFaceCount):
                    (owner<0 || owner>=system->space->ids.size || !system->space->byId[owner] || edge>=topology->importedEdgeCount))) {
                    snapshot->result=REPLAY_SNAPSHOT_INVALID_TRANSFER;break;
                }
                TerrainPolygon clipped{};
                if(tagged) {
                    clipped=topology->importedFiniteFaces[faceIndex].polygon;
                    if(low!=clipped.vertices[0][2] || high!=clipped.vertices[2][2]){snapshot->result=REPLAY_SNAPSHOT_INVALID_TRANSFER;break;}
                } else if(!terrainImportedEdgeClip(&topology->importedEdges[edge],low,high,&clipped)) {
                    snapshot->result=REPLAY_SNAPSHOT_INVALID_TRANSFER;break;
                }
                terrain=freeTerrainSlot(system);
                if(!terrain){snapshot->result=REPLAY_SNAPSHOT_INVALID_BINDING;break;}
                if(importedTerrainInitialize(system,terrain,topology,clipped,tagged?nullptr:system->space->byId[owner],edge,id,tagged?&topology->importedFiniteFaces[faceIndex]:nullptr)!=COLLISION_SYSTEM_OK) {
                    snapshot->result=REPLAY_SNAPSHOT_INVALID_BINDING;break;
                }
                if(tagged){terrain->participant.importedFiniteFace=&topology->importedFiniteFaces[faceIndex];terrain->participant.importedFiniteTopology=topology;}
            }
            if(terrain)collisionTerrainShapeSnapshot(terrain,snapshot);
        }
    }
    replaySnapshotEndSection(snapshot);
}

namespace {
static int collisionLocalVector65(CarMovement* movement, float local[4], const float value[4])
{
    const RigidBody* body = carMovementCollisionBody(movement);
    if (!body) { movement->result = CAR_MOVEMENT_INVALID_BINDING; return 0; }
    float inverse[16];
    vectorMatrixTranspose(inverse, body->motion.orientation);
    vectorMatrixTransformPoint(local, inverse, value);
    return 1;
}
}

// PAL1D83D0 CarCollisionBody::AddDamage.
void carMovementRecordCollisionDamage(CarMovement* movement, const float lever[4], float magnitude)
{
    if (movement->bindings.damage) {
        float local[4];
        if (!collisionLocalVector65(movement, local, lever)) return;
        carDamageAdd(movement->bindings.damage, local, magnitude * 0.013000000268220901f);
    }
    const CarMovementPlayer* player = movement->bindings.player;
    if (player && (movement->bindings.race && movement->bindings.race->mode != 4 && movement->bindings.race->mode != 7 && movement->bindings.race->mode != 5 && movement->bindings.race->mode != 8 && movement->bindings.race->mode != 9)) {
        const auto* feedback=movement->bindings.feedback;
        if(!feedback || !feedback->input || !feedback->flow ||
           !feedback->frontend || !feedback->players) {
            movement->result=CAR_MOVEMENT_INVALID_BINDING;
            return;
        }
        // PAL1D84B0 calls PortRumbleImpact synchronously. Its existing source
        // gates read the same live flow, session and player option owners.
        joystickPortRumbleImpact(*feedback->input,player->controllerPort,magnitude,
            *feedback->flow,feedback->session,*feedback->frontend,*feedback->players);
    }
    if (movement->bindings.pursuit && 1.0f <= magnitude) {
        int32_t carContact = 0;
        const CollisionSystem* system = movement->collisionSystem;
        if (!system || !movement->collisionParticipant) {
            movement->result = CAR_MOVEMENT_INVALID_BINDING;
            return;
        }
        for (const CollisionPair* pair = system->pairRoot.next; pair != &system->pairRoot; pair = pair->next) {
            if (!pair->impact || (pair->first != movement->collisionParticipant &&
                                  pair->second != movement->collisionParticipant)) continue;
            if (pair->first->shape->kind == 0 && pair->second->shape->kind == 0) {
                carContact = 1;
                break;
            }
        }
        if (pursuitCollisionRecord(movement->bindings.pursuit, movement, magnitude, carContact) != PURSUIT_COLLISION_OK)
            movement->result = CAR_MOVEMENT_PURSUIT_FAILURE;
    }
}

// PAL1D8550 CarCollisionBody::AnimateCollisionReaction.
void carMovementRecordCollisionFeedback(CarMovement* movement, const float impulse[4], float magnitude)
{
    auto* visual=movement->bindings.owner ? movement->bindings.owner->visual : nullptr;
    if (visual && 4.0f < magnitude) {
        int32_t variant = 6;
        int32_t priority = 2;
        if (20.0f < magnitude) {
            float local[4];
            if (!collisionLocalVector65(movement, local, impulse)) return;
            if (fabsf(local[1]) < fabsf(local[0])) variant = 0.0f < local[0] ? 10 : 7;
            else variant = 0.0f < local[1] ? 9 : 8;
            priority = 3;
        }
        // PAL1D864C targets AnimatedDriver::BeginCollision, not audio.
        carDriverVisualRequestAnimation(visual,variant,priority);
        if(carDriverVisualResult(visual)!=CAR_DRIVER_VISUAL_OK) {
            movement->result=CAR_MOVEMENT_PRESENTATION_FAILURE;
            return;
        }
    }
    if (movement->bindings.player && 4.0f < magnitude) {
        float local[4];
        if (!collisionLocalVector65(movement, local, impulse)) return;
        carMovementSteeringImpact(movement, local, magnitude);
    }
}

// Checked native adapter for the two distinct original dispatch operations.
void carMovementRecordCollisionImpact(CarMovement* movement, const float impulse[4],
                                      const float lever[4], float magnitude)
{
    carMovementRecordCollisionDamage(movement, lever, magnitude);
    if(movement->result==CAR_MOVEMENT_OK)
        carMovementRecordCollisionFeedback(movement, impulse, magnitude);
}


// C ABI entry point for the native member.
bool carCollisionAllowsControl(const CarCollisionState *collision)
{
    if (collision->policy->collisionDisabled || collision->policy->secondaryCollisionDisabled) return false;
    return collisionShapeAllowsContact(collision->shape);
}
