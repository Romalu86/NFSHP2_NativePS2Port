#include "indep/inc/HeliSheet.hpp"
#include "bware/inc/bMath.hpp"
#include "indep/inc/TrackPath.hpp"
#include "indep/inc/Scenery.hpp"
#include "indep/inc/Texture.hpp"
#include "bware/inc/bChunk.hpp"
#include "bware/inc/bWare.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_map>
#include <functional>

#include <math.h>
#include <string.h>

// Host flight-support authoring from the actual selected native scene. SIM
// contains wheel floors, but omits opaque tunnel roofs and mountain shells.
// Keep finite source triangles and their real static transforms, not boxes or
// a new flight controller. The32m cells are a lookup only, with exact triangle
// containment after lookup. No texture decoding/allocation occurs in Query.
struct AerialSourceGeometry {
    struct Face {
        std::array<std::array<float,3>,3> vertices;
        double area;
        std::array<float,4> physicalPlane{};
        bool physical{};
        uint32_t sourceCompartment{UINT32_MAX};
        uint32_t sourceGround{UINT32_MAX};
        const EditorMarkerSolidGeometry::Strip* renderStrip{};
        uint32_t renderTransform{UINT32_MAX};
        uint32_t renderTriangleEnd{};
    };
    std::vector<Face> faces;
    // Native59 shadow-only receivers use the actual opaque raster contract.
    // Keep flight support faces and their identifiers unchanged.
    std::vector<Face> shadowFaces;
    std::vector<std::array<float,16>> renderTransforms;
    size_t opaqueFaceCount{};
    std::unordered_map<uint64_t,std::vector<uint32_t>> cells;
    std::unordered_map<uint64_t,std::vector<uint32_t>> shadowCells;
    static uint64_t Key(int32_t x,int32_t y) noexcept
    {return (uint64_t(static_cast<uint32_t>(x))<<32)|static_cast<uint32_t>(y);}
    static int32_t Cell(float value) noexcept {return static_cast<int32_t>(std::floor(value/32.0f));}
    bool Query(const float point[2],float* height) const
    {
        const auto cell=cells.find(Key(Cell(point[0]),Cell(point[1])));if(cell==cells.end())return false;
        bool found=false;double upper=0;
        for(const auto index:cell->second) {
            const auto& face=faces[index];if(face.physical || face.area==0)continue;
            const auto& a=face.vertices[0];const auto& b=face.vertices[1];const auto& c=face.vertices[2];
            const double x=point[0],y=point[1];
            const double ab=(double(b[0])-a[0])*(y-a[1])-(double(b[1])-a[1])*(x-a[0]);
            const double bc=(double(c[0])-b[0])*(y-b[1])-(double(c[1])-b[1])*(x-b[0]);
            const double ca=(double(a[0])-c[0])*(y-c[1])-(double(a[1])-c[1])*(x-c[0]);
            if(ab<0 || bc<0 || ca<0)continue;
            const double z=(bc*a[2]+ca*b[2]+ab*c[2])/face.area;
            if(!found || upper<z){found=true;upper=z;}
        }
        if(found && height)*height=static_cast<float>(upper);return found;
    }
    bool Allows(const Face& face,const TerrainSurface* surface) const
    {
        if(!surface)return true;
        if(face.physical) {
            hp2::Require(surface->topology && face.sourceGround<surface->topology->importedGroundCount,
                "Source flight face lost its physical SIM owner");
            TerrainPolygon owner{};owner.encoded=surface->topology->polygons+face.sourceGround;
            return terrainImportedLayerAllows(surface,&owner);
        }
        // Directory/global scenery is permanently selected by the original
        // scene owner (Scenery::CollectSections90..99); ordinary source
        // instances retain the exact immutable strip compartment identity.
        return (face.sourceCompartment>=90u && face.sourceCompartment<100u) ||
            terrainImportedCompartmentAllows(surface,face.sourceCompartment);
    }
    bool ContactBelow(const float point[3],AerialSupportSweep* output,const TerrainSurface* surface=nullptr) const
    {
        const auto cell=cells.find(Key(Cell(point[0]),Cell(point[1])));if(cell==cells.end())return false;
        bool found=false;double upper=0;AerialSupportSweep result{};
        for(const auto index:cell->second) {
            const auto& face=faces[index];
            if(face.area==0 || (surface && face.physical) || !Allows(face,surface))continue;
            const auto& a=face.vertices[0];const auto& b=face.vertices[1];const auto& c=face.vertices[2];
            const double x=point[0],y=point[1];
            const double ab=(double(b[0])-a[0])*(y-a[1])-(double(b[1])-a[1])*(x-a[0]);
            const double bc=(double(c[0])-b[0])*(y-b[1])-(double(c[1])-b[1])*(x-b[0]);
            const double ca=(double(a[0])-c[0])*(y-c[1])-(double(a[1])-c[1])*(x-c[0]);
            if(ab<0 || bc<0 || ca<0)continue;
            double z;
            if(face.physical){const auto& p=face.physicalPlane;z=(p[3]-p[0]*x-p[1]*y)/p[2];}
            else z=(bc*a[2]+ca*b[2]+ab*c[2])/face.area;
            if(z>point[2] || (found && z<=upper))continue;
            found=true;upper=z;result.sourceKind=face.physical?1u:0u;result.sourceFace=index;
        }
        if(found && output) {
            result.requiredHeight=result.supportHeight=result.maximumHeight=static_cast<float>(upper+5.5);
            result.distance=static_cast<float>(point[2]-upper);result.position[0]=point[0];result.position[1]=point[1];*output=result;
        }
        return found;
    }
    bool SegmentClear(const float from[3],const float to[3],double* parameter=nullptr,
        uint32_t* sourceFace=nullptr,uint32_t* sourceKind=nullptr,double* vertices=nullptr,double* plane=nullptr,
        const TerrainSurface* surface=nullptr,bool nearestGround=false) const
    {
        bool hit=false;double closest=std::numeric_limits<double>::max();
        const double delta[3]{double(to[0])-from[0],double(to[1])-from[1],double(to[2])-from[2]};
        const int32_t firstX=Cell(std::min(from[0],to[0])),lastX=Cell(std::max(from[0],to[0]));
        const int32_t firstY=Cell(std::min(from[1],to[1])),lastY=Cell(std::max(from[1],to[1]));
        for(int32_t x=firstX;x<=lastX;++x)for(int32_t y=firstY;y<=lastY;++y) {
            const auto cell=cells.find(Key(x,y));if(cell==cells.end())continue;
            for(const auto index:cell->second) {
                const auto& face=faces[index];if(!Allows(face,surface))continue;
                std::array<std::array<double,3>,3> v{};
                for(unsigned n=0;n<3;++n)for(unsigned axis=0;axis<3;++axis)v[n][axis]=face.vertices[n][axis];
                if(face.physical)for(auto& point:v) {
                    const auto& p=face.physicalPlane;point[2]=(double(p[3])-p[0]*point[0]-p[1]*point[1])/p[2];
                }
                double first[3],second[3],offset[3];
                for(unsigned axis=0;axis<3;++axis) {
                    first[axis]=double(v[1][axis])-v[0][axis];
                    second[axis]=double(v[2][axis])-v[0][axis];
                    offset[axis]=double(from[axis])-v[0][axis];
                }
                const double cross[3]{delta[1]*second[2]-delta[2]*second[1],delta[2]*second[0]-delta[0]*second[2],delta[0]*second[1]-delta[1]*second[0]};
                const double determinant=first[0]*cross[0]+first[1]*cross[1]+first[2]*cross[2];
                if(determinant==0.0)continue;
                const double u=(offset[0]*cross[0]+offset[1]*cross[1]+offset[2]*cross[2])/determinant;
                if(u<0.0 || u>1.0)continue;
                const double q[3]{offset[1]*first[2]-offset[2]*first[1],offset[2]*first[0]-offset[0]*first[2],offset[0]*first[1]-offset[1]*first[0]};
                const double w=(delta[0]*q[0]+delta[1]*q[1]+delta[2]*q[2])/determinant;
                if(w<0.0 || u+w>1.0)continue;
                const double t=(second[0]*q[0]+second[1]*q[1]+second[2]*q[2])/determinant;
                if(t>=0.0 && t<=1.0) {
                    double contactPlane[4]{};
                    if(nearestGround) {
                        if(t>=closest)continue;
                        if(face.physical)for(unsigned axis=0;axis<4;++axis)contactPlane[axis]=face.physicalPlane[axis];
                        else {
                            contactPlane[0]=first[1]*second[2]-first[2]*second[1];
                            contactPlane[1]=first[2]*second[0]-first[0]*second[2];
                            contactPlane[2]=first[0]*second[1]-first[1]*second[0];
                            contactPlane[3]=contactPlane[0]*v[0][0]+contactPlane[1]*v[0][1]+contactPlane[2]*v[0][2];
                        }
                        if(contactPlane[2]!=0) {
                            const auto gap=[&](const float* p){return (contactPlane[0]*p[0]+contactPlane[1]*p[1]+contactPlane[2]*p[2]-contactPlane[3])/contactPlane[2];};
                            if(!(gap(from)>0 && gap(to)<0))continue;
                        }
                        closest=t;hit=true;
                    }
                    if(parameter)*parameter=t;if(sourceFace)*sourceFace=index;if(sourceKind)*sourceKind=face.physical?1u:0u;
                    if(vertices)for(unsigned n=0;n<3;++n)for(unsigned axis=0;axis<3;++axis)vertices[n*3+axis]=v[n][axis];
                    if(plane) {
                        if(nearestGround)std::copy_n(contactPlane,4,plane);
                        else if(face.physical)for(unsigned axis=0;axis<4;++axis)plane[axis]=face.physicalPlane[axis];
                        else {
                            plane[0]=first[1]*second[2]-first[2]*second[1];plane[1]=first[2]*second[0]-first[0]*second[2];plane[2]=first[0]*second[1]-first[1]*second[0];
                            const double length=std::sqrt(plane[0]*plane[0]+plane[1]*plane[1]+plane[2]*plane[2]);
                            for(unsigned axis=0;axis<3;++axis)plane[axis]/=length;
                            plane[3]=plane[0]*v[0][0]+plane[1]*v[0][1]+plane[2]*v[0][2];
                        }
                    }
                    if(!nearestGround)return false;
                }
            }
        }
        return !hit;
    }
    void Add(Face face,bool shadowOnly=false)
    {
        auto& a=face.vertices[0];auto& b=face.vertices[1];auto& c=face.vertices[2];
        const double nx=(double(b[1])-a[1])*(double(c[2])-a[2])-(double(b[2])-a[2])*(double(c[1])-a[1]);
        const double ny=(double(b[2])-a[2])*(double(c[0])-a[0])-(double(b[0])-a[0])*(double(c[2])-a[2]);
        face.area=(double(b[0])-a[0])*(double(c[1])-a[1])-(double(b[1])-a[1])*(double(c[0])-a[0]);
        if(nx==0 && ny==0 && face.area==0)return;
        if(face.area<0){std::swap(b,c);face.area=-face.area;}
        auto& destination=shadowOnly?shadowFaces:faces;auto& lookup=shadowOnly?shadowCells:cells;
        const auto index=static_cast<uint32_t>(destination.size());destination.push_back(face);
        // Preserve SourceObstacleFaceCount's previous point-support meaning.
        // Vertical opaque faces are additional sweep obstacles, not floors.
        if(!shadowOnly && !face.physical && face.area!=0)++opaqueFaceCount;
        const int32_t firstX=Cell(std::min({a[0],b[0],c[0]})),lastX=Cell(std::max({a[0],b[0],c[0]}));
        const int32_t firstY=Cell(std::min({a[1],b[1],c[1]})),lastY=Cell(std::max({a[1],b[1],c[1]}));
        for(int32_t x=firstX;x<=lastX;++x)for(int32_t y=firstY;y<=lastY;++y)lookup[Key(x,y)].push_back(index);
    }
    bool Sweep(const float from[2],const float to[2],float risePerDistance,AerialSupportSweep* output) const
    {
        const double dx=double(to[0])-from[0],dy=double(to[1])-from[1],squared=dx*dx+dy*dy,length=std::sqrt(squared);
        bool found=false;double required=0,maximum=0;AerialSupportSweep result{};
        const auto accept=[&](double t,double z,uint32_t index) {
            const double support=z+5.5,atFrom=support-double(risePerDistance)*length*t;
            if(!found || maximum<support)maximum=support;
            if(!found || required<atFrom){required=atFrom;result.supportHeight=static_cast<float>(support);
                result.distance=static_cast<float>(length*t);result.position[0]=static_cast<float>(from[0]+dx*t);
                result.position[1]=static_cast<float>(from[1]+dy*t);result.sourceKind=faces[index].physical?1u:0u;result.sourceFace=index;}
            found=true;
        };
        const int32_t firstX=Cell(std::min(from[0],to[0])),lastX=Cell(std::max(from[0],to[0]));
        const int32_t firstY=Cell(std::min(from[1],to[1])),lastY=Cell(std::max(from[1],to[1]));
        for(int32_t x=firstX;x<=lastX;++x)for(int32_t y=firstY;y<=lastY;++y) {
            const auto cell=cells.find(Key(x,y));if(cell==cells.end())continue;
            for(const auto index:cell->second) {
                const auto& face=faces[index];const auto& v=face.vertices;
                if(face.area!=0) {
                    double first=0,last=1;bool outside=false;
                    for(int edge=0;edge<3;++edge){const auto& a=v[edge];const auto& b=v[(edge+1)%3];
                        const double begin=(double(b[0])-a[0])*(double(from[1])-a[1])-(double(b[1])-a[1])*(double(from[0])-a[0]);
                        const double end=(double(b[0])-a[0])*(double(to[1])-a[1])-(double(b[1])-a[1])*(double(to[0])-a[0]);
                        if(begin<0 && end<0){outside=true;break;}
                        if(begin<0)first=std::max(first,begin/(begin-end));
                        if(end<0)last=std::min(last,begin/(begin-end));
                    }
                    if(outside || first>last)continue;
                    for(const double t:{first,last}) {
                        const double px=from[0]+dx*t,py=from[1]+dy*t;double z;
                        if(face.physical){const auto& p=face.physicalPlane;z=(p[3]-p[0]*px-p[1]*py)/p[2];}
                        else{const double ab=(double(v[1][0])-v[0][0])*(py-v[0][1])-(double(v[1][1])-v[0][1])*(px-v[0][0]);
                            const double bc=(double(v[2][0])-v[1][0])*(py-v[1][1])-(double(v[2][1])-v[1][1])*(px-v[1][0]);
                            const double ca=(double(v[0][0])-v[2][0])*(py-v[2][1])-(double(v[0][1])-v[2][1])*(px-v[2][0]);
                            z=(bc*v[0][2]+ca*v[1][2]+ab*v[2][2])/face.area;}
                        accept(t,z,index);
                    }
                } else {
                    // A vertical opaque triangle has a finite projected line,
                    // not a floor. Its exact vertical slice still obstructs a
                    // crossing segment; retain the top from actual edges.
                    for(int edge=0;edge<3;++edge){const auto& a=v[edge];const auto& b=v[(edge+1)%3];
                        const double ex=double(b[0])-a[0],ey=double(b[1])-a[1],qx=double(a[0])-from[0],qy=double(a[1])-from[1],den=dx*ey-dy*ex;
                        if(den!=0){const double t=(qx*ey-qy*ex)/den,u=(qx*dy-qy*dx)/den;if(t>=0 && t<=1 && u>=0 && u<=1)accept(t,a[2]+(double(b[2])-a[2])*u,index);}
                        else if(squared>0 && qx*dy-qy*dx==0){const double ta=(qx*dx+qy*dy)/squared,tb=((double(b[0])-from[0])*dx+(double(b[1])-from[1])*dy)/squared;
                            if(ta==tb){if(ta>=0 && ta<=1)accept(ta,std::max(a[2],b[2]),index);}
                            else{const double first=std::max(0.0,std::min(ta,tb)),last=std::min(1.0,std::max(ta,tb));if(first<=last)for(const double t:{first,last})accept(t,a[2]+(double(b[2])-a[2])*((t-ta)/(tb-ta)),index);}}
                        else if(squared==0){const double edgeSquared=ex*ex+ey*ey;
                            if(edgeSquared>0 && qx*ey-qy*ex==0){const double u=-(qx*ex+qy*ey)/edgeSquared;if(u>=0 && u<=1)accept(0,a[2]+(double(b[2])-a[2])*u,index);}
                            else if(edgeSquared==0 && qx==0 && qy==0)accept(0,std::max(a[2],b[2]),index);}
                    }
                }
            }
        }
        if(found && output){result.requiredHeight=static_cast<float>(required);result.maximumHeight=static_cast<float>(maximum);*output=result;}
        return found;
    }
    explicit AerialSourceGeometry(const hp2::SceneryResources& scene,const TerrainTopology* terrain)
    {
        std::unordered_map<const hp2::TextureInfo*,bool> opacity;
        const auto opaqueTexture=[&](uint32_t key) {
            const auto* registry=scene.Models().resourceRegistry;
            hp2::Require(registry,"Source flight geometry has no canonical texture registry");
            const auto* descriptor=registry->FindTexture(key);const auto* texture=hp2::textureInfoForDescriptor(descriptor);
            hp2::Require(texture && texture->descriptor && texture->descriptor->authoredRecord,
                "Source flight geometry has no actual retained texture");
            const auto cached=opacity.find(texture);if(cached!=opacity.end())return cached->second;
            bool opaque=true;const auto* wire=texture->descriptor->authoredRecord;size_t offset=0;
            for(uint32_t level=0;level<=wire[0x6e] && opaque;++level) {
                hp2::Require(level<16,"Source flight texture has an invalid mip count");
                const auto bytes=hp2::ReadU32(wire+0x44)>>(2*level);uint32_t width{},height{};
                const auto rgba=hp2::DecodeTextureMipRgba(*texture,level,offset,bytes,width,height);offset+=bytes;
                for(size_t pixel=3;pixel<rgba.size();pixel+=4)if(rgba[pixel]!=255){opaque=false;break;}
            }
            opacity.emplace(texture,opaque);return opaque;
        };
        const auto opaqueMaterial=[&](const EditorMarkerSolidGeometry::PcTrackStrip& source) {
            if(source.sourceSky || (source.layer!=0 && source.layer!=6) || !source.depthWrite || source.depthCompare==1)return false;
            const bool alphaPass=source.alphaCompare==0 || source.alphaCompare==8 ||
                (source.alphaCompare==3 && source.alphaReference==255) ||
                (source.alphaCompare==4 && source.alphaReference==255) ||
                (source.alphaCompare==5 && source.alphaReference<255) ||
                (source.alphaCompare==6 && source.alphaReference!=255) || source.alphaCompare==7;
            if(!alphaPass || (source.blendEnabled && !((source.sourceBlend==2 && source.destinationBlend==1) ||
                (source.sourceBlend==5 && source.destinationBlend==6))))return false;
            if(!source.textureEnabled || source.technique==5)return true;
            // Exact alpha operands of the retained source material formula.
            // Mix requires both possible colors opaque; its mask may vary.
            if(source.technique==1 || source.technique==6)return opaqueTexture(source.textureKeys[0]);
            if(source.technique==2)return opaqueTexture(source.textureKeys[0]) && opaqueTexture(source.textureKeys[1]);
            if(source.technique==3 || source.technique==4)return opaqueTexture(source.textureKeys[0]) && opaqueTexture(source.textureKeys[1]) &&
                (source.technique==3 || opaqueTexture(source.textureKeys[3]));
            if(source.technique==8)return opaqueTexture(source.textureKeys[0]) && opaqueTexture(source.textureKeys[1]) && opaqueTexture(source.textureKeys[2]);
            // Animated material7 is not an immutable obstacle opacity owner.
            return false;
        };
        const auto& scenery=scene.Native();
        for(size_t sectionIndex=0;sectionIndex<scenery.loadedSectionCount;++sectionIndex) {
            const auto& section=*scenery.loadedSections[sectionIndex];
            for(size_t instanceIndex=0;instanceIndex<section.instanceCount;++instanceIndex) {
                const auto& instance=section.instances[instanceIndex];
                if(instance.modelIndex<0 || static_cast<size_t>(instance.modelIndex)>=section.modelCount)continue;
                const auto& model=section.models[instance.modelIndex];const auto* solid=model.levels[0].solid;
                const auto* matrix=scene.StaticRenderFrame(section,instanceIndex);
                if(model.facade[0] || !matrix || !solid || !solid->geometry || solid->vertexAnimation || solid->animationTree.nodeCount)continue;
                const auto renderTransform=static_cast<uint32_t>(renderTransforms.size());renderTransforms.push_back(*matrix);
                for(const auto& strip:solid->geometry->strips) {
                    if(!strip.pcTrack || strip.sourceColors.size()!=strip.positions.size())continue;
                    const auto& source=*strip.pcTrack;
                    const bool originalOpaque=opaqueMaterial(source);
                    // ONE/ZERO overwrites RGB and depth regardless of output
                    // alpha. The unconditional alpha test cannot cut a hole.
                    // PC light-map alpha is often below255 even on solid roads.
                    const bool opaqueOverwrite=!source.sourceSky && (source.layer==0 || source.layer==6) &&
                        source.depthWrite && source.depthCompare!=1 &&
                        (source.alphaCompare==0 || source.alphaCompare==8) &&
                        (!source.blendEnabled || (source.sourceBlend==2 && source.destinationBlend==1));
                    if(!originalOpaque && !opaqueOverwrite)continue;
                    for(size_t triangle=0;triangle+2<strip.nativeTriangleOrder.size();triangle+=3) {
                        Face face{};bool opaque=true;face.renderStrip=&strip;face.renderTransform=renderTransform;
                        face.renderTriangleEnd=std::max({strip.nativeTriangleOrder[triangle],strip.nativeTriangleOrder[triangle+1],strip.nativeTriangleOrder[triangle+2]});
                        face.sourceCompartment=strip.pcTrack->sourceCompartment;
                        if(face.sourceCompartment==UINT32_MAX)face.sourceCompartment=section.number;
                        for(size_t vertex=0;vertex<3;++vertex) {
                            const auto index=strip.nativeTriangleOrder[triangle+vertex];
                            if(strip.sourceColors[index][3]!=255)opaque=false;
                            const auto& p=strip.positions[index];const auto& m=*matrix;
                            for(size_t axis=0;axis<3;++axis)face.vertices[vertex][axis]=((m[axis]*p[0]+m[4+axis]*p[1])+m[8+axis]*p[2])+m[12+axis];
                        }
                        if(originalOpaque && opaque)Add(face);
                        else if(opaqueOverwrite)Add(face,true);
                    }
                }
            }
        }
        // The immutable source SIM is also a support owner. Use its native
        // physical plane over its exact finite footprint, regardless of a
        // car's current contact-layer/PCW. Do not allocate/touch live caches.
        if(terrain)for(size_t i=0;i<terrain->importedGroundCount;++i) {
            hp2::Require(i<terrain->polygonCount,"Flight source ground has no original encoded polygon owner");
            const auto& ground=terrain->importedGround[i];if(!(ground.normal[2]>0))continue;
            const float xx=ground.normal[0]*ground.normal[0],yy=ground.normal[1]*ground.normal[1],zz=ground.normal[2]*ground.normal[2];
            const float inverse=1.0f/std::sqrt((xx+yy)+zz);std::array<float,4> plane{};
            for(int axis=0;axis<3;++axis)plane[axis]=ground.normal[axis]*inverse;
            plane[3]=(ground.corners[0][0]*plane[0]+ground.corners[0][1]*plane[1])+ground.corners[0][2]*plane[2];
            const std::array<std::array<int,3>,2> triangles{{{{0,1,2}},{{2,3,0}}}};
            const int triangleCount=(terrain->polygons[i].flags&16u)?2:1;
            for(int triangle=0;triangle<triangleCount;++triangle) {
                const auto& indices=triangles[triangle];
                Face face{};face.physical=true;face.physicalPlane=plane;
                face.sourceCompartment=ground.compartment;face.sourceGround=static_cast<uint32_t>(i);
                for(int v=0;v<3;++v)for(int axis=0;axis<3;++axis)face.vertices[v][axis]=ground.corners[indices[v]][axis];
                Add(face);
            }
        }
    }
};

hp2::AerialSourceRenderAdmission::AerialSourceRenderAdmission(const EcstasyFrame& frame,std::int32_t view)
{
    const auto selected=[&](const auto& draw){return draw.strip && draw.strip->pcTrack && draw.view && draw.view->id==view;};
    entries_.reserve(static_cast<std::size_t>(std::count_if(frame.Commands().begin(),frame.Commands().end(),selected)));
    for(const auto& draw:frame.Commands())if(selected(draw)) {
        const auto& matrix=draw.LocalToWorld();
        if(std::all_of(matrix.begin(),matrix.end(),[](float lane){return std::isfinite(lane);}))entries_.push_back({draw.strip,matrix,draw.pcTrackDisableMask});
    }
    const auto less=[](const Entry& a,const Entry& b){return a.strip!=b.strip?std::less<const void*>()(a.strip,b.strip):a.matrix<b.matrix;};
    std::sort(entries_.begin(),entries_.end(),less);
    std::size_t output=0;
    for(std::size_t index=0;index<entries_.size();++index) {
        const auto entry=entries_[index];
        if(output && entries_[output-1].strip==entry.strip && entries_[output-1].matrix==entry.matrix)
            entries_[output-1].disabled&=entry.disabled; // Any admitted draw may supply this exact triangle.
        else entries_[output++]=entry;
    }
    entries_.resize(output);
}

bool hp2::AerialSourceRenderAdmission::Allows(const void* strip,const std::array<float,16>& matrix,std::uint32_t triangleEnd) const
{
    const Entry key{strip,matrix,0};
    const auto less=[](const Entry& a,const Entry& b){return a.strip!=b.strip?std::less<const void*>()(a.strip,b.strip):a.matrix<b.matrix;};
    const auto found=std::lower_bound(entries_.begin(),entries_.end(),key,less);
    return found!=entries_.end() && found->strip==strip && found->matrix==matrix &&
        (triangleEnd>=64 || !(found->disabled&(std::uint64_t{1}<<triangleEnd)));
}

void hp2::aerialNavigationSourceRenderReceivers(const AerialNavigation* navigation,
    const TerrainSurface* surface,const TerrainPolygon* physical,
    const float minimum[2],const float maximum[2],std::vector<AerialSourceRenderFace>& output,
    const AerialSourceRenderAdmission* activeScene)
{
    output.clear();
    if(!navigation || !navigation->sourceGeometry || !surface || !surface->topology ||
        !physical || !physical->encoded || !terrainImportedLayerAllows(surface,physical))return;
    const auto* topology=surface->topology;
    const auto ground=physical->encoded-topology->polygons;
    hp2::Require(ground>=0 && static_cast<size_t>(ground)<topology->importedGroundCount,
        "Visual shadow receiver lost its exact source SIM owner");
    const auto compartment=topology->importedGround[ground].compartment;
    if(!terrainImportedCompartmentAllows(surface,compartment))return;
    const auto& geometry=*navigation->sourceGeometry;
    const float lower[2]{std::max(minimum[0],physical->minimum[0]),std::max(minimum[1],physical->minimum[1])};
    const float upper[2]{std::min(maximum[0],physical->maximum[0]),std::min(maximum[1],physical->maximum[1])};
    if(lower[0]>upper[0] || lower[1]>upper[1])return;
    const int32_t firstX=AerialSourceGeometry::Cell(lower[0]),lastX=AerialSourceGeometry::Cell(upper[0]);
    const int32_t firstY=AerialSourceGeometry::Cell(lower[1]),lastY=AerialSourceGeometry::Cell(upper[1]);
    const auto collect=[&](const auto& sourceFaces,const auto& lookup,uint32_t base) {
    for(int32_t x=firstX;x<=lastX;++x)for(int32_t y=firstY;y<=lastY;++y) {
        const auto cell=lookup.find(AerialSourceGeometry::Key(x,y));if(cell==lookup.end())continue;
        for(const auto index:cell->second) {
            const auto& face=sourceFaces[index];const auto& v=face.vertices;const auto identity=base+index;
            if(face.physical || face.area==0.0)continue;
            if(!activeScene && face.sourceCompartment!=compartment)continue;
            if(std::max({v[0][0],v[1][0],v[2][0]})<lower[0] ||
                std::min({v[0][0],v[1][0],v[2][0]})>upper[0] ||
                std::max({v[0][1],v[1][1],v[2][1]})<lower[1] ||
                std::min({v[0][1],v[1][1],v[2][1]})>upper[1])continue;
            if(std::any_of(output.begin(),output.end(),[&](const auto& item){return item.sourceFace==identity;}))continue;
            if(activeScene) {
                // Native58: a collision carrier's compartment is not the
                // drawable deck's owner. Borrow the exact admitted opaque
                // static draw, including its current view's alias mask.
                // A hidden road variant never becomes a receiver merely
                // because its immutable source face shares these XY bounds.
                hp2::Require(face.renderTransform<geometry.renderTransforms.size(),"Shadow source face lost its static instance transform");
                if(!activeScene->Allows(face.renderStrip,geometry.renderTransforms[face.renderTransform],face.renderTriangleEnd))continue;
            }
            AerialSourceRenderFace result{};result.vertices=v;result.sourceFace=identity;
            const double a[3]{double(v[1][0])-v[0][0],double(v[1][1])-v[0][1],double(v[1][2])-v[0][2]};
            const double b[3]{double(v[2][0])-v[0][0],double(v[2][1])-v[0][1],double(v[2][2])-v[0][2]};
            result.plane={a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0],0.0};
            result.plane[3]=result.plane[0]*v[0][0]+result.plane[1]*v[0][1]+result.plane[2]*v[0][2];
            output.push_back(result);
        }
    }
    };
    collect(geometry.faces,geometry.cells,0);
    if(activeScene && topology->nativePreparedInputVersion>=59)
        collect(geometry.shadowFaces,geometry.shadowCells,static_cast<uint32_t>(geometry.faces.size()));
    std::sort(output.begin(),output.end(),[](const auto& a,const auto& b){return a.sourceFace<b.sourceFace;});
}

int32_t aerialNavigationSourceSweep(const AerialNavigation* navigation,const float from[2],
    const float to[2],float risePerDistance,AerialSupportSweep* result)
{
    if(!navigation || !navigation->sourceGeometry || !std::isfinite(risePerDistance) || risePerDistance<0 ||
        !std::isfinite(from[0]) || !std::isfinite(from[1]) || !std::isfinite(to[0]) || !std::isfinite(to[1]))return 0;
    return navigation->sourceGeometry->Sweep(from,to,risePerDistance,result)?1:0;
}

int32_t aerialNavigationSourceSegmentClear(const AerialNavigation* navigation,const float from[3],const float to[3])
{
    hp2::Require(navigation && navigation->sourceGeometry && from && to,
        "Source flight segment has no actual finite geometry owner");
    for(unsigned axis=0;axis<3;++axis)hp2::Require(std::isfinite(from[axis]) && std::isfinite(to[axis]),
        "Source flight segment contains a non-finite coordinate");
    return navigation->sourceGeometry->SegmentClear(from,to)?1:0;
}
int32_t aerialNavigationSourceContactBelow(const AerialNavigation* navigation,const float point[3],AerialSupportSweep* result)
{
    hp2::Require(navigation && navigation->sourceGeometry && point,"Source body contact has no actual finite geometry owner");
    for(unsigned axis=0;axis<3;++axis)hp2::Require(std::isfinite(point[axis]),"Source body contact contains a non-finite coordinate");
    return navigation->sourceGeometry->ContactBelow(point,result)?1:0;
}
int32_t aerialNavigationSourceSegmentClearInContext(const AerialNavigation* navigation,const TerrainSurface* surface,
    const float from[3],const float to[3])
{
    hp2::Require(navigation && navigation->sourceGeometry && surface && surface->topology && from && to,
        "Source aircraft segment has no borrowed physical terrain owner");
    for(unsigned axis=0;axis<3;++axis)hp2::Require(std::isfinite(from[axis]) && std::isfinite(to[axis]),
        "Source aircraft segment contains a non-finite coordinate");
    return navigation->sourceGeometry->SegmentClear(from,to,nullptr,nullptr,nullptr,nullptr,nullptr,surface)?1:0;
}
int32_t aerialNavigationSourceContactBelowInContext(const AerialNavigation* navigation,const TerrainSurface* surface,
    const float point[3],AerialSupportSweep* result)
{
    hp2::Require(navigation && navigation->sourceGeometry && surface && surface->topology && point,
        "Source aircraft contact has no borrowed physical terrain owner");
    for(unsigned axis=0;axis<3;++axis)hp2::Require(std::isfinite(point[axis]),
        "Source aircraft contact contains a non-finite coordinate");
    return navigation->sourceGeometry->ContactBelow(point,result,surface)?1:0;
}
int32_t aerialNavigationSourceSegmentHit(const AerialNavigation* navigation,const float from[3],const float to[3],
    double* parameter,uint32_t* sourceFace,uint32_t* sourceKind,double vertices[9],double plane[4])
{
    hp2::Require(navigation && navigation->sourceGeometry && from && to,"Source flight observation has no actual finite geometry owner");
    for(unsigned axis=0;axis<3;++axis)hp2::Require(std::isfinite(from[axis]) && std::isfinite(to[axis]),"Source flight observation contains a non-finite coordinate");
    return navigation->sourceGeometry->SegmentClear(from,to,parameter,sourceFace,sourceKind,vertices,plane)?0:1;
}

int32_t aerialNavigationSourceGroundCrossing(const AerialNavigation* navigation,const float from[3],const float to[3],
    double* parameter,double vertices[9],double plane[4])
{
    hp2::Require(navigation && navigation->sourceGeometry && from && to,"Source ground crossing has no finite world owner");
    for(unsigned axis=0;axis<3;++axis)hp2::Require(std::isfinite(from[axis]) && std::isfinite(to[axis]),"Source ground crossing contains a non-finite coordinate");
    return navigation->sourceGeometry->SegmentClear(from,to,parameter,nullptr,nullptr,vertices,plane,nullptr,true)?0:1;
}

void aerialNavigationPolygonInitialize(AerialNavigationPolygon* polygon, const float vertices[4][4],
                                       int32_t count, uint8_t flags)
{
    memset(polygon,0,sizeof(*polygon));
    polygon->vertexCount=(int8_t)count;polygon->flags=flags;
    polygon->minimumX=polygon->maximumX=vertices[0][0];
    for (int32_t vertex=0;vertex<count;++vertex) {
        for (int lane=0;lane<3;++lane) polygon->vertices[vertex][lane]=vertices[vertex][lane];
        polygon->minimumX=minimumFinite(polygon->minimumX,vertices[vertex][0]);
        polygon->maximumX=maximumFinite(polygon->maximumX,vertices[vertex][0]);
    }
}

float aerialNavigationHeight(const AerialNavigationPolygon* polygon, const float point[2])
{
    const float* first=polygon->vertices[0];
    const float* second=polygon->vertices[1];
    const float* third=polygon->vertices[2];
    if (polygon->vertexCount!=3) {
        const float dy=point[1]-third[1],dx=point[0]-third[0];
        const float edgeY=first[1]-third[1],edgeX=first[0]-third[0];
        const float positive=edgeY*dx,negative=edgeX*dy;
        if (!(positive-negative<=0.0f)) {
            first=polygon->vertices[2];second=polygon->vertices[3];third=polygon->vertices[0];
        }
    }
    float firstEdge[3],secondEdge[3],normal[3];
    for (int lane=0;lane<3;++lane) {
        firstEdge[lane]=second[lane]-first[lane];
        secondEdge[lane]=third[lane]-first[lane];
    }
    for (int lane=0;lane<3;++lane) {
        const int next=(lane+1)%3,last=(lane+2)%3;
        const float positive=firstEdge[next]*secondEdge[last],negative=secondEdge[next]*firstEdge[last];
        normal[lane]=positive-negative;
    }
    const float xx=normal[0]*normal[0],yy=normal[1]*normal[1],zz=normal[2]*normal[2];
    const float inverseLength=finiteRatio(1.0f,sqrtf((xx+yy)+zz));
    for (int lane=0;lane<3;++lane) normal[lane]=normal[lane]*inverseLength;
    const float x=normal[0]*polygon->vertices[0][0],y=normal[1]*polygon->vertices[0][1];
    const float z=normal[2]*polygon->vertices[0][2];
    const float constant=(x+y)+z;
    const float px=normal[0]*point[0],py=normal[1]*point[1];
    return finiteRatio(constant-(px+py),normal[2]);
}


void aerialNavigationBind(AerialNavigation* navigation, AerialNavigationPolygon* polygons, int16_t count)
{
    memset(navigation,0,sizeof(*navigation));
    navigation->polygons=polygons;navigation->count=count;
    aerialNavigationBuildLookup(navigation);
}

int32_t aerialNavigationContains(const AerialNavigationPolygon* polygon, const float point[2])
{
    if (point[0]<polygon->minimumX || polygon->maximumX<point[0]) return 0;
    for (int index=0;index<polygon->vertexCount;++index) {
        const float* first=polygon->vertices[index];
        const float* second=polygon->vertices[(index+1)%polygon->vertexCount];
        const float x=point[0]-first[0],y=point[1]-first[1];
        const float edgeX=second[0]-first[0],edgeY=second[1]-first[1];
        const float positive=edgeY*x,negative=edgeX*y;
        if (0.0f<positive-negative) return 0;
    }
    return 1;
}

static int32_t lookupBin(float value,float minimum,float maximum)
{
    const float numerator=value-minimum,denominator=maximum-minimum;
    const float fraction=finiteRatio(numerator,denominator);
    int32_t index=convertFloatToInt32(fraction*256.0f);
    if (index<0) index=0;
    if (index>255) index=255;
    return index;
}

void aerialNavigationBuildLookup(AerialNavigation* navigation)
{
    navigation->minimumX=100000000.0f;navigation->maximumX=-100000000.0f;navigation->maximumSpan=0;
    for (int index=0;index<navigation->count;++index) {
        const AerialNavigationPolygon* polygon=&navigation->polygons[index];
        navigation->minimumX=minimumFinite(navigation->minimumX,polygon->minimumX);
        navigation->maximumX=maximumFinite(navigation->maximumX,polygon->maximumX);
        navigation->maximumSpan=maximumFinite(navigation->maximumSpan,polygon->maximumX-polygon->minimumX);
    }
    int polygon=0;
    for (int bin=0;bin<256;++bin) {
        while (polygon<navigation->count-1 &&
                lookupBin(navigation->polygons[polygon].minimumX,navigation->minimumX,navigation->maximumX)<bin)
            ++polygon;
        navigation->bins[bin]=(int16_t)polygon;
    }
}

namespace {
bool sourceFlightInsideEdge(const float point[2],const float first[2],const float second[2])
{
    return (first[1]-second[1])*(point[0]-second[0])<=
        (point[1]-second[1])*(first[0]-second[0]);
}
bool sourceFlightRoadSides(const TrackRoute* route,const TrackRouteSection& section,int index,
    float left[2],float right[2])
{
    const auto& node=route->nodes[index];
    const int other=index+1<section.endNode?index+1:index-1;
    float dx=route->nodes[other].point[0]-node.point[0],dy=route->nodes[other].point[1]-node.point[1];
    if(other<index){dx=-dx;dy=-dy;}
    float squared=dx*dx+dy*dy;
    // An imported coincident terminal decision is not extra road area.
    if(!(squared>0.0f) && index>section.firstNode) {
        dx=node.point[0]-route->nodes[index-1].point[0];dy=node.point[1]-route->nodes[index-1].point[1];
        squared=dx*dx+dy*dy;
    }
    if(!(squared>0.0f))return false;
    const float inverse=1.0f/sqrtf(squared);dx*=inverse;dy*=inverse;
    const auto& source=route->sourceRoadNodes[index];
    left[0]=node.point[0]+dy*source.leftWidth;left[1]=node.point[1]-dx*source.leftWidth;
    right[0]=node.point[0]+dy*source.rightWidth;right[1]=node.point[1]-dx*source.rightWidth;
    return true;
}
bool sourceFlightRoadHeight(const TrackRoute* route,const float point[2],float* height)
{
    float closest=0.0f,selectedHeight=0.0f;bool selected=false;
    for(int s=0;s<route->sectionCount;++s) {
        const auto& section=route->sections[s];
        for(int i=section.firstNode;i+1<section.endNode;++i) {
            float left[2],right[2],nextLeft[2],nextRight[2];
            if(!sourceFlightRoadSides(route,section,i,left,right) ||
               !sourceFlightRoadSides(route,section,i+1,nextLeft,nextRight))continue;
            const float area=(right[0]-left[0])*(nextRight[1]-left[1])-
                (right[1]-left[1])*(nextRight[0]-left[0]);
            if(area==0.0f || !sourceFlightInsideEdge(point,left,right) ||
                !sourceFlightInsideEdge(point,right,nextRight) || !sourceFlightInsideEdge(point,nextRight,nextLeft) ||
                !sourceFlightInsideEdge(point,nextLeft,left))continue;
            const auto& first=route->nodes[i];const auto& second=route->nodes[i+1];
            const float dx=second.point[0]-first.point[0],dy=second.point[1]-first.point[1],squared=dx*dx+dy*dy;
            if(!(squared>0.0f))continue;
            float t=((point[0]-first.point[0])*dx+(point[1]-first.point[1])*dy)/squared;
            if(t<0.0f)t=0.0f;else if(t>1.0f)t=1.0f;
            const float ex=point[0]-(first.point[0]+dx*t),ey=point[1]-(first.point[1]+dy*t),distance=ex*ex+ey*ey;
            if(!selected || distance<closest) {
                selected=true;closest=distance;const float firstHeight=route->sourceRoadNodes[i].elevation;
                selectedHeight=firstHeight+t*(route->sourceRoadNodes[i+1].elevation-firstHeight);
            }
        }
    }
    if(selected && height)*height=selectedHeight;
    return selected;
}
bool sourceFlightGroundHeight(TerrainSurface* surface,const float point[2],float* height)
{
    // HeliSheet is a 2D flight-support surface, not a wheel/contact layer.
    // Refresh the same native8m interest cache even when a large lower-floor
    // lastGround quad contains this XY; otherwise a newly entered upper deck
    // can remain absent from that car-style fast path's local polygon list.
    terrainSurfaceUpdate(surface,point,8.0f,nullptr);
    bool selected=false;float upper=0.0f;
    const auto* topology=surface->topology;
    for(size_t i=0;i<surface->groundCount;++i) {
        const auto* polygon=surface->polygons[i];
        if(!polygon->encoded || !(polygon->plane[2]>0.0f) ||
            point[1]<polygon->minimum[1] || polygon->maximum[1]<point[1])continue;
        const auto index=polygon->encoded-topology->polygons;
        if(index<0 || static_cast<size_t>(index)>=topology->importedGroundCount ||
            !terrainImportedCompartmentAllows(surface,topology->importedGround[index].compartment))continue;
        AerialNavigationPolygon footprint{};
        footprint.vertexCount=polygon->vertexCount;
        footprint.minimumX=polygon->minimum[0];footprint.maximumX=polygon->maximum[0];
        for(int v=0;v<polygon->vertexCount;++v)
            for(unsigned axis=0;axis<3;++axis)footprint.vertices[v][axis]=polygon->vertices[v][axis];
        float area=0.0f;
        for(int v=1;v+1<polygon->vertexCount;++v) {
            const auto* first=polygon->vertices[0];const auto* second=polygon->vertices[v];const auto* third=polygon->vertices[v+1];
            area+=(second[0]-first[0])*(third[1]-first[1])-(second[1]-first[1])*(third[0]-first[0]);
        }
        // An exactly vertical/degenerate source face has no finite2D support
        // area. Do not turn its projected line into an infinite height region.
        if(area==0.0f)continue;
        if(!aerialNavigationContains(&footprint,point))continue;
        const float current=(polygon->plane[3]-(point[0]*polygon->plane[0]+point[1]*polygon->plane[1]))/polygon->plane[2];
        if(!selected || upper<current){selected=true;upper=current;}
    }
    if(selected && height)*height=upper;
    return selected;
}
}

static int32_t sourceFlightQuery(AerialNavigation* navigation,const float point[2],float* height,
    uint32_t* flags,bool allowRibbon)
{
        float ground=0.0f;
        // Opaque selected-layout world geometry is a finite support owner in
        // its own right, including roofs/landscape outside wheel SIM coverage.
        bool found=navigation->sourceGeometry && navigation->sourceGeometry->Query(point,&ground);
        const auto* route=navigation->sourceGroundRoute;
        TrackRouteLocation road{};trackRouteLocationInitialize(&road);trackRouteUpdateLocation(route,&road,point);
        if(road.node && route->sourceRoadNodes) {
        const auto index=road.node-route->nodes;const auto& section=route->sections[road.node->section];
        if(index>=0 && index+1<section.endNode) {
        float t=road.parameter-static_cast<float>(index-section.firstNode);
        if(t<0.0f)t=0.0f;else if(t>1.0f)t=1.0f;
        const float first=route->sourceRoadNodes[index].elevation;
        const float query[4]{point[0],point[1],first+t*(route->sourceRoadNodes[index+1].elevation-first),1.0f};
        // The existing source road-height query owns the ordered compartment
        // context. Its car-layer result is not the aircraft's flight height:
        // an active bridge/roof above that road must also support the sheet.
        terrainSurfaceElevation(navigation->sourceGround,query,nullptr,nullptr,nullptr);
        float floor=0.0f;bool floorFound=sourceFlightGroundHeight(navigation->sourceGround,point,&floor);
        // A PC AIP reference centre can legitimately lie outside mesh.sim:
        // Tropics AI_center14 node4 is4.257m from the nearest authored floor.
        // PAL attacks still query that exact road pose as a 2D HeliSheet.
        // Author only the existing AIP width ribbon into the imported sheet,
        // with its source interpolated height; no nearest-plane extension,
        // padding, controller change or extra ground collision is introduced.
        if(!floorFound && allowRibbon)floorFound=sourceFlightRoadHeight(route,point,&floor);
        if(floorFound && (!found || ground<floor)){ground=floor;found=true;}
        }
        }
        if(!found)return 0;
        // Explicit imported-course flight-support authoring: native Chopper
        // follows ground roads, whereas PHG follows separate PC air roads.
        // Use the PC source minimum clearance (police_support_x87) above the
        // actual upper active terrain. It is not a PHG/model-origin correction
        // or original PAL sheet parity. All PAL flight/attack logic stays in
        // Chopper. Its position-aware binding adds the immutable PHG's
        // actual finite path height above this physical support minimum.
        if(height)*height=ground+5.5f;
        if(flags)*flags=0;
        return 1;
}

int32_t aerialNavigationSourcePhysicalQuery(AerialNavigation* navigation,const float point[2],
    float* height,uint32_t* flags)
{
    if(!navigation->count && navigation->sourceGround && navigation->sourceGroundRoute)
        return sourceFlightQuery(navigation,point,height,flags,false);
    return aerialNavigationQuery(navigation,point,height,flags);
}

int32_t aerialNavigationSourceRoadQuery(const AerialNavigation* navigation,const float point[2],float* height)
{
    return navigation && navigation->sourceGroundRoute && navigation->sourceGroundRoute->sourceRoadNodes && point &&
        sourceFlightRoadHeight(navigation->sourceGroundRoute,point,height);
}

int32_t aerialNavigationQuery(AerialNavigation* navigation, const float point[2], float* height, uint32_t* flags)
{
    if(!navigation->count && navigation->sourceGround && navigation->sourceGroundRoute)
        return sourceFlightQuery(navigation,point,height,flags,true);
    if (!navigation->count) return 0;
    int selected=-1,cached=-1;
    for (int index=0;index<3;++index) {
        const int candidate=navigation->recent[index];
        if (candidate>=0 && aerialNavigationContains(&navigation->polygons[candidate],point)) {
            selected=candidate;cached=index;break;
        }
    }
    if (selected<0) {
        const int seed=navigation->bins[lookupBin(point[0],navigation->minimumX,navigation->maximumX)];
        for (int index=seed;index<navigation->count && navigation->polygons[index].minimumX<=point[0];++index)
            if (aerialNavigationContains(&navigation->polygons[index],point)) {selected=index;break;}
        if (selected<0)
            for (int index=seed-1;index>=0 && point[0]-navigation->maximumSpan<=navigation->polygons[index].minimumX;--index)
                if (aerialNavigationContains(&navigation->polygons[index],point)) {selected=index;break;}
        cached=2;
    }
    if (selected<0) return 0;
    const AerialNavigationPolygon* polygon=&navigation->polygons[selected];
    if (height) *height=aerialNavigationHeight(polygon,point);
    if (flags) *flags=polygon->flags;
    for (int index=cached-1;index>=0;--index) navigation->recent[index+1]=navigation->recent[index];
    navigation->recent[0]=(int16_t)selected;
    return 1;
}

// Native typed resource transport owned by the original HeliSheet unit.
#include "bware/inc/bChunk.hpp"
#include "bware/inc/bWare.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <array>

namespace hp2 {
namespace {
float real(const std::uint8_t* bytes)
{
    const std::uint32_t bits=ReadU32(bytes);
    float value;std::memcpy(&value,&bits,sizeof(value));
    Require(std::isfinite(value),"Airborne corridor contains a non-finite coordinate");
    return value;
}
}

AerialNavigationData::AerialNavigationData(const std::vector<std::uint8_t>& track,const NativeTrackWorldFrame& frame,
    TerrainTopology* sourceTerrain,const TrackRoute* sourceRoute,const SceneryResources* sourceScenery)
{
    aerialNavigationBind(&navigation_,nullptr,0);
    bool sourceFound=false;
    for(const auto& chunk:ReadChunks(track))if(chunk.id==0x34803u) {
        Require(!sourceFound && chunk.size>=32,"Source airborne graph repeats or truncates its descriptor");sourceFound=true;
        const auto* p=track.data()+chunk.payloadOffset;
        const auto sections=ReadU32(p+8),nodes=ReadU32(p+12),ends=ReadU32(p+16);
        Require(ReadU32(p)==0x31474850u && ReadU32(p+4)==1 && ReadU32(p+20)==32 &&
            ReadU32(p+24)==32 && ReadU32(p+28)==12 && sections>0 && sections<=2048 &&
            nodes>=2 && nodes<=262144 && ends>0 && ends<=4096 &&
            std::uint64_t(32)+std::uint64_t(sections)*32+std::uint64_t(nodes)*32+std::uint64_t(ends)*12==chunk.size,
            "Source airborne graph version/count/stride is invalid");
        sourceSections_.resize(sections);sourceNodes_.resize(nodes);
        const auto* nodeBytes=p+32+std::size_t(sections)*32;
        const auto* endpointBytes=nodeBytes+std::size_t(nodes)*32;
        std::vector<std::array<float,3>> endpoints(ends),junctions;
        for(std::uint32_t i=0;i<ends;++i) {
            for(int a=0;a<3;++a)endpoints[i][a]=real(endpointBytes+std::size_t(i)*12+a*4);
            frame.Point(endpoints[i].data());
        }
        for(std::uint32_t i=0;i<nodes;++i) {
            const auto* row=nodeBytes+std::size_t(i)*32;auto& node=sourceNodes_[i];
            for(int a=0;a<3;++a)node.position[a]=real(row+a*4);
            node.leftWidth=real(row+12);node.rightWidth=real(row+16);node.preference=real(row+20);
            node.speed=real(row+24);node.arcDistance=real(row+28);
            frame.Point(node.position);
            if(frame.reflectLegacyY){std::swap(node.leftWidth,node.rightWidth);node.preference=-node.preference;}
            Require(node.leftWidth>=0 && node.rightWidth>=0 && node.speed>0 && node.arcDistance>=0,
                "Source airborne sample has an invalid authored width/speed/distance");
        }
        std::uint32_t nextNode=0;
        for(std::uint32_t i=0;i<sections;++i) {
            const auto* row=p+32+std::size_t(i)*32;auto& section=sourceSections_[i];
            section.sourceIndex=ReadU32(row);section.firstNode=ReadU32(row+4);section.nodeCount=ReadU32(row+8);
            section.endpoints[0]=ReadU32(row+12);section.endpoints[1]=ReadU32(row+16);
            section.length=real(row+20);section.authoredValue=real(row+24);section.initialUseCount=ReadU32(row+28);
            Require(section.sourceIndex==i && section.firstNode==nextNode && section.nodeCount>=2 &&
                section.nodeCount<=nodes-nextNode && section.endpoints[0]<ends && section.endpoints[1]<ends && section.length>0,
                "Source airborne section has an invalid sample/endpoint range");
            for(int end=0;end<2;++end) {
                const auto& point=sourceNodes_[section.firstNode+(end?section.nodeCount-1:0)];
                Require(std::equal(point.position,point.position+3,endpoints[section.endpoints[end]].begin()),
                    "Source airborne section endpoint differs from its actual authored node");
                // Original insert_path_section visits start then finish in
                // section order. coincident_endpoint compares all three
                // axes with strict |delta|<1, keeping the first matching
                // representative; exact-coordinate equality splits real
                // source helicopter junctions. This is the source threshold,
                // not a generated weld epsilon or a transitive union.
                const auto found=std::find_if(junctions.begin(),junctions.end(),[&](const auto& candidate) {
                    for(unsigned axis=0;axis<3;++axis)
                        if(!(std::abs(double(candidate[axis])-point.position[axis])<1.0))return false;
                    return true;
                });
                section.junctions[end]=static_cast<std::uint32_t>(found-junctions.begin());
                if(found==junctions.end())junctions.push_back({point.position[0],point.position[1],point.position[2]});
            }
            Require(sourceNodes_[nextNode].arcDistance==0 &&
                sourceNodes_[nextNode+section.nodeCount-1].arcDistance==section.length,
                "Source airborne section distance does not span its retained samples");
            for(std::uint32_t n=1;n<section.nodeCount;++n)Require(
                sourceNodes_[nextNode+n-1].arcDistance<sourceNodes_[nextNode+n].arcDistance,
                "Source airborne samples do not advance in authored distance order");
            nextNode+=section.nodeCount;
        }
        Require(nextNode==nodes,"Source airborne graph contains unowned samples");
        navigation_.sourceSections=sourceSections_.data();navigation_.sourceNodes=sourceNodes_.data();
        navigation_.sourceSectionCount=sections;navigation_.sourceNodeCount=nodes;
        navigation_.sourceJunctionCount=static_cast<std::uint32_t>(junctions.size());
        // A PHG may contain several literal disconnected routes. Label the
        // existing undirected junction graph once; never weld endpoints or
        // synthesize links to make a pursuit target reachable.
        std::vector<std::uint32_t> parents(junctions.size());
        for(std::uint32_t j=0;j<parents.size();++j)parents[j]=j;
        const auto componentRoot=[&](std::uint32_t vertex) {
            auto root=vertex;while(parents[root]!=root)root=parents[root];
            while(vertex!=root){const auto next=parents[vertex];parents[vertex]=root;vertex=next;}
            return root;
        };
        for(const auto& section:sourceSections_) {
            const auto first=componentRoot(section.junctions[0]),last=componentRoot(section.junctions[1]);
            if(first!=last)parents[std::max(first,last)]=std::min(first,last);
        }
        sourceComponents_.resize(sections);
        for(std::uint32_t s=0;s<sections;++s)sourceComponents_[s]=componentRoot(sourceSections_[s].junctions[0]);
        navigation_.sourceComponents=sourceComponents_.data();
    }
    if(sourceFound && sourceTerrain && sourceRoute) {
        Require(sourceRoute->sourceRoadNodes && sourceRoute->nodeCount>0,
            "Imported flight-support surface has no source ground road");
        terrainSurfaceInitialize(&sourceGround_,sourceTerrain);
        navigation_.sourceGround=&sourceGround_;navigation_.sourceGroundRoute=sourceRoute;
        if(sourceScenery) {
            sourceGeometry_=std::make_unique<AerialSourceGeometry>(*sourceScenery,sourceTerrain);
            navigation_.sourceGeometry=sourceGeometry_.get();
        }
    }
    for (const auto& group : ReadChunks(track)) {
        if (group.id!=0x80034800u) continue;
        Chunk header{},records{};
        for (const auto& chunk : ReadChunks(track,group.payloadOffset,group.size)) {
            if (chunk.id==0x34801u) header=chunk;
            if (chunk.id==0x34802u) records=chunk;
        }
        Require(header.id && header.size>=536 && records.id,"Incomplete airborne road corridor resource");
        const std::size_t first=(records.payloadOffset+15u)&~std::size_t(15u);
        Require(first<=records.endOffset && (records.endOffset-first)%64==0,
                "Airborne road corridor has a partial aligned polygon");
        const std::size_t count=(records.endOffset-first)/64;
        Require(count<=static_cast<std::size_t>(std::numeric_limits<std::int16_t>::max()) &&
                    ReadU16(track.data()+header.payloadOffset)==count,"Airborne road corridor count differs");
        polygons_.resize(count);
        for (std::size_t index=0;index<count;++index) {
            const auto* bytes=track.data()+first+64*index;
            auto& polygon=polygons_[index];
            polygon.vertexCount=static_cast<std::int8_t>(bytes[44]);polygon.flags=bytes[45];
            Require(polygon.vertexCount==3 || polygon.vertexCount==4,"Airborne polygon is not a triangle or quad");
            for (int vertex=0;vertex<4;++vertex)
                for (int lane=0;lane<3;++lane) polygon.vertices[vertex][lane]=real(bytes+vertex*16+lane*4);
            if(frame.reflectLegacyY) {
                for(auto& vertex:polygon.vertices)frame.Point(vertex);
                for(unsigned lane=0;lane<4;++lane)std::swap(polygon.vertices[1][lane],polygon.vertices[polygon.vertexCount-1][lane]);
            }
            polygon.minimumX=real(bytes+12);polygon.maximumX=real(bytes+28);
            Require(polygon.minimumX<=polygon.maximumX &&
                        (!index || polygons_[index-1].minimumX<=polygon.minimumX),
                    "Airborne corridor polygons are not in their authored X order");
        }
        navigation_.polygons=polygons_.data();navigation_.count=static_cast<std::int16_t>(count);
        aerialNavigationBuildLookup(&navigation_);
        return;
    }
}

AerialNavigationData::~AerialNavigationData()
{
    if(navigation_.sourceGround)terrainSurfaceDispose(&sourceGround_);
}
std::size_t AerialNavigationData::SourceObstacleFaceCount() const noexcept
{
    return sourceGeometry_?sourceGeometry_->opaqueFaceCount:0;
}
}

namespace {
void sourceAirSample(const AerialNavigation& navigation,std::uint32_t index,float arc,AerialSourceProjection& out)
{
    const auto& section=navigation.sourceSections[index];
    arc=std::max(0.0f,std::min(arc,section.length));
    std::uint32_t segment=0;
    while(segment+2<section.nodeCount && navigation.sourceNodes[section.firstNode+segment+1].arcDistance<arc)++segment;
    const auto& a=navigation.sourceNodes[section.firstNode+segment];const auto& b=navigation.sourceNodes[section.firstNode+segment+1];
    const float fraction=(arc-a.arcDistance)/(b.arcDistance-a.arcDistance);
    out.section=index;out.segment=segment;out.fraction=fraction;out.arcDistance=arc;
    for(int axis=0;axis<3;++axis)out.position[axis]=a.position[axis]+(b.position[axis]-a.position[axis])*fraction;
    out.speed=a.speed+(b.speed-a.speed)*fraction;
}
// PC path_frame::sample_target advances its lookahead over XZ horizontal
// segment lengths. PHG1 arcDistance remains the original 3D source value;
// use that arc only to locate/interpolate the retained segment.
float sourceAirHorizontalSpan(const AerialNavigation& navigation,std::uint32_t index,float first,float last)
{
    const auto& section=navigation.sourceSections[index];
    const float low=std::min(first,last),high=std::max(first,last);float result=0;
    for(std::uint32_t n=0;n+1<section.nodeCount;++n) {
        const auto& a=navigation.sourceNodes[section.firstNode+n];const auto& b=navigation.sourceNodes[section.firstNode+n+1];
        const float from=std::max(low,a.arcDistance),to=std::min(high,b.arcDistance);
        if(to>from)result+=std::hypot(b.position[0]-a.position[0],b.position[1]-a.position[1])*
            ((to-from)/(b.arcDistance-a.arcDistance));
    }
    return result;
}
float sourceAirAdvanceHorizontal(const AerialNavigation& navigation,std::uint32_t index,float arc,
    float boundary,int direction,float distance)
{
    const auto& section=navigation.sourceSections[index];
    for(std::uint32_t step=0;step+1<section.nodeCount;++step) {
        const auto n=direction>0?step:section.nodeCount-2-step;
        const auto& a=navigation.sourceNodes[section.firstNode+n];const auto& b=navigation.sourceNodes[section.firstNode+n+1];
        const float from=direction>0?std::max(arc,a.arcDistance):std::min(arc,b.arcDistance);
        const float to=direction>0?std::min(boundary,b.arcDistance):std::max(boundary,a.arcDistance);
        if((to-from)*direction<=0)continue;
        const float span=std::hypot(b.position[0]-a.position[0],b.position[1]-a.position[1])*
            (std::abs(to-from)/(b.arcDistance-a.arcDistance));
        if(distance<=span)return from+(to-from)*(span>0?distance/span:0);
        distance-=span;
    }
    return boundary;
}
}

int32_t aerialNavigationSourceProject(const AerialNavigation* navigation,const float point[3],AerialSourceProjection* out)
{
    if(!navigation || !navigation->sourceSectionCount || !point || !out)return 0;
    double best=std::numeric_limits<double>::max();
    for(std::uint32_t s=0;s<navigation->sourceSectionCount;++s) {
        const auto& section=navigation->sourceSections[s];
        for(std::uint32_t n=0;n+1<section.nodeCount;++n) {
            const auto& a=navigation->sourceNodes[section.firstNode+n];const auto& b=navigation->sourceNodes[section.firstNode+n+1];
            double projection=0,length=0;for(int axis=0;axis<3;++axis) {
                const double delta=double(b.position[axis])-a.position[axis];length+=delta*delta;
                projection+=(double(point[axis])-a.position[axis])*delta;
            }
            if(!(length>0))continue;
            const double fraction=std::max(0.0,std::min(1.0,projection/length));double distance=0;
            for(int axis=0;axis<3;++axis) {
                const double delta=double(point[axis])-(a.position[axis]+(double(b.position[axis])-a.position[axis])*fraction);
                distance+=delta*delta;
            }
            if(distance<best) {best=distance;sourceAirSample(*navigation,s,
                a.arcDistance+(b.arcDistance-a.arcDistance)*static_cast<float>(fraction),*out);}
        }
    }
    return best<std::numeric_limits<double>::max();
}

namespace {
int32_t sourceAirContinue(const AerialNavigation& navigation,const AerialSourceProjection& first,
    float advance,AerialSourceProjection& goal,AerialSourceCursor& cursor)
{
    uint32_t index=first.section;float arc=first.arcDistance;int direction=cursor.currentDirection;
    for(uint32_t step=0;step<=navigation.sourceSectionCount*2+2;++step) {
        const auto& section=navigation.sourceSections[index];
        const float boundary=direction>0?section.length:0.0f;
        const float span=sourceAirHorizontalSpan(navigation,index,arc,boundary);
        const auto junction=section.junctions[direction>0?1:0];
        int32_t next=-1;int nextDirection=0;
        // Original update_path_branch retains an eligible following ref.
        if(step==0 && cursor.nextSection>=0 &&
            navigation.sourceSections[cursor.nextSection].junctions[cursor.nextDirection>0?0:1]==junction) {
            next=cursor.nextSection;nextDirection=cursor.nextDirection;
        } else {
            int32_t firstCandidate=-1,preferred=-1;
            for(uint32_t s=0;s<navigation.sourceSectionCount;++s)if(s!=index) {
                const auto& candidate=navigation.sourceSections[s];
                if(candidate.junctions[0]!=junction && candidate.junctions[1]!=junction)continue;
                if(firstCandidate<0)firstCandidate=static_cast<int32_t>(s);
                if(candidate.junctions[0]==junction && (preferred<0 ||
                    candidate.initialUseCount<navigation.sourceSections[preferred].initialUseCount))preferred=static_cast<int32_t>(s);
            }
            next=preferred>=0?preferred:firstCandidate;
            if(next>=0)nextDirection=navigation.sourceSections[next].junctions[0]==junction?1:-1;
            else {next=static_cast<int32_t>(index);nextDirection=-direction;}
        }
        // Original update_path_branch aliases current as following at a
        // terminal, with the opposite direction. Sample through that link.
        if(step==0) {cursor.nextSection=next;cursor.nextDirection=nextDirection;}
        if(advance<=span) {
            sourceAirSample(navigation,index,sourceAirAdvanceHorizontal(navigation,index,arc,boundary,direction,
                std::min(advance,span)),goal);return 1;
        }
        advance-=span;index=static_cast<uint32_t>(next);direction=nextDirection;
        arc=direction>0?0.0f:navigation.sourceSections[index].length;
    }
    return 0;
}

int32_t sourceAirPlan(const AerialNavigation* navigation,const AerialSourceProjection& first,
    const AerialSourceProjection& last,float lookahead,AerialSourceProjection* goal,AerialSourceCursor* cursor)
{
    if(!goal || !std::isfinite(lookahead) || lookahead<0 || navigation->sourceJunctionCount>4096)return 0;
    // Source graphs are immutable. This bounded temporary path solve has no
    // per-frame allocation or additional state requiring replay serialization.
    std::array<float,4096> distances;distances.fill(std::numeric_limits<float>::max());
    std::array<std::uint32_t,4096> nextSection;nextSection.fill(UINT32_MAX);
    std::array<int,4096> nextDirection{};std::array<bool,4096> visited{};
    const auto& destination=navigation->sourceSections[last.section];
    for(int end=0;end<2;++end) {
        const auto j=destination.junctions[end];const float distance=end?destination.length-last.arcDistance:last.arcDistance;
        if(distance<distances[j]) {distances[j]=distance;nextSection[j]=last.section;nextDirection[j]=end?-1:1;}
    }
    for(std::uint32_t step=0;step<navigation->sourceJunctionCount;++step) {
        std::uint32_t selected=UINT32_MAX;float best=std::numeric_limits<float>::max();
        for(std::uint32_t j=0;j<navigation->sourceJunctionCount;++j)if(!visited[j] && distances[j]<best){selected=j;best=distances[j];}
        if(selected==UINT32_MAX)break;visited[selected]=true;
        for(std::uint32_t s=0;s<navigation->sourceSectionCount;++s) {
            const auto& section=navigation->sourceSections[s];
            for(int end=0;end<2;++end)if(section.junctions[end]==selected) {
                // Original weighted_graph_plan_route uses length + .01.
                const auto other=section.junctions[1-end];const float candidate=best+section.length+0.01f;
                if(candidate<distances[other]) {distances[other]=candidate;nextSection[other]=s;nextDirection[other]=end?1:-1;}
            }
        }
    }
    std::uint32_t sectionIndex=first.section;float arc=first.arcDistance;
    const auto& start=navigation->sourceSections[first.section];
    float remaining=std::numeric_limits<float>::max();int direction=0;
    if(first.section==last.section){remaining=std::abs(last.arcDistance-first.arcDistance);direction=last.arcDistance>=first.arcDistance?1:-1;}
    for(int end=0;end<2;++end) {
        const float distance=(end?start.length-first.arcDistance:first.arcDistance)+distances[start.junctions[end]];
        if(distance<remaining){remaining=distance;direction=end?1:-1;}
    }
    if(!direction || remaining==std::numeric_limits<float>::max())
        return cursor?sourceAirContinue(*navigation,first,lookahead,*goal,*cursor):0;
    if(cursor) {
        if(cursor->currentDirection!=direction) {
            // Reversing the retained path reverses its whole travel frame,
            // including a terminal's current-as-following alias. Leaving a
            // self-previous in the old direction makes the next update reject
            // an otherwise valid source reference.
            std::swap(cursor->previousSection,cursor->nextSection);
            std::swap(cursor->previousDirection,cursor->nextDirection);
            cursor->previousDirection=-cursor->previousDirection;
            cursor->nextDirection=-cursor->nextDirection;
        }
        cursor->currentDirection=direction;
        const auto junction=start.junctions[direction>0?1:0];
        const auto next=nextSection[junction];
        cursor->nextSection=next==UINT32_MAX || next==first.section?-1:static_cast<int32_t>(next);
        cursor->nextDirection=cursor->nextSection<0?0:nextDirection[junction];
        if(first.section==last.section && (last.arcDistance-first.arcDistance)*direction>=0 &&
            remaining==std::abs(last.arcDistance-first.arcDistance)) {
            cursor->nextSection=-1;cursor->nextDirection=0;
        }
    }
    float advance=lookahead;
    for(std::uint32_t step=0;step<=navigation->sourceSectionCount*2+2;++step) {
        const auto& section=navigation->sourceSections[sectionIndex];
        float boundary=direction>0?section.length:0.0f;
        if(sectionIndex==last.section && (last.arcDistance-arc)*direction>=0 &&
            std::abs(last.arcDistance-arc)<=std::abs(boundary-arc))boundary=last.arcDistance;
        const float span=sourceAirHorizontalSpan(*navigation,sectionIndex,arc,boundary);
        if(advance<=span || boundary==last.arcDistance && sectionIndex==last.section) {
            const float selected=sourceAirAdvanceHorizontal(*navigation,sectionIndex,arc,boundary,direction,std::min(advance,span));
            sourceAirSample(*navigation,sectionIndex,selected,*goal);return 1;
        }
        advance-=span;const auto junction=section.junctions[direction>0?1:0];
        sectionIndex=nextSection[junction];direction=nextDirection[junction];
        if(sectionIndex==UINT32_MAX || !direction)return 0;
        arc=direction>0?0.0f:navigation->sourceSections[sectionIndex].length;
    }
    return 0;
}
}

int32_t aerialNavigationSourceRoute(const AerialNavigation* navigation,const float from[3],
    const float to[3],float lookahead,AerialSourceProjection* goal)
{
    AerialSourceProjection first{},last{};
    if(!aerialNavigationSourceProject(navigation,from,&first) ||
        !aerialNavigationSourceProject(navigation,to,&last))return 0;
    return sourceAirPlan(navigation,first,last,lookahead,goal,nullptr);
}

namespace {
bool sourceAirDirection(int32_t direction) {return direction==1 || direction==-1;}
bool sourceAirSection(const AerialNavigation* navigation,int32_t index)
{
    return navigation && index>=0 && static_cast<uint32_t>(index)<navigation->sourceSectionCount;
}
bool sourceAirLinked(const AerialNavigation& navigation,int32_t first,int32_t second)
{
    if(first==second)return false;
    const auto& a=navigation.sourceSections[first];const auto& b=navigation.sourceSections[second];
    return a.junctions[0]==b.junctions[0] || a.junctions[0]==b.junctions[1] ||
        a.junctions[1]==b.junctions[0] || a.junctions[1]==b.junctions[1];
}
double sourceAirProjectSection(const AerialNavigation& navigation,uint32_t index,const float point[3],
    bool horizontal,AerialSourceProjection& out,uint32_t firstSegment=0,uint32_t lastSegment=UINT32_MAX)
{
    const auto& section=navigation.sourceSections[index];double best=std::numeric_limits<double>::max();
    for(uint32_t node=firstSegment;node+1<section.nodeCount && node<=lastSegment;++node) {
        const auto& a=navigation.sourceNodes[section.firstNode+node];
        const auto& b=navigation.sourceNodes[section.firstNode+node+1];
        double dot=0,length=0;
        for(int axis=0;axis<(horizontal?2:3);++axis) {
            const double delta=double(b.position[axis])-a.position[axis];
            dot+=(double(point[axis])-a.position[axis])*delta;length+=delta*delta;
        }
        if(!(length>0))continue;
        const double fraction=std::clamp(dot/length,0.0,1.0);double distance=0;
        for(int axis=0;axis<(horizontal?2:3);++axis) {
            const double delta=double(point[axis])-a.position[axis]-(double(b.position[axis])-a.position[axis])*fraction;
            distance+=delta*delta;
        }
        if(distance<best) {
            best=distance;sourceAirSample(navigation,index,
                a.arcDistance+(b.arcDistance-a.arcDistance)*static_cast<float>(fraction),out);
        }
    }
    return best;
}
double sourceAirProjectOwned(const AerialNavigation& navigation,const AerialSourceCursor& cursor,
    const float point[3],bool horizontal,AerialSourceProjection& out)
{
    const auto current=static_cast<uint32_t>(cursor.currentSection);
    const auto segment=static_cast<uint32_t>(cursor.currentSegment);
    double best=sourceAirProjectSection(navigation,current,point,horizontal,out,segment,segment);
    // Source locate_path_sample(-1,0,+1) context, in3D for the live cursor
    // and XY for the height query. Both consumers share the same ownership.
    for(const int step:{-1,1}) {
        int32_t index=cursor.currentSection,neighbor=cursor.currentSegment+step;
        if(neighbor<0 || static_cast<uint32_t>(neighbor)+1>=navigation.sourceSections[current].nodeCount) {
            const bool following=step*cursor.currentDirection>0;
            index=following?cursor.nextSection:cursor.previousSection;
            if(index<0)continue;
            const int direction=following?cursor.nextDirection:cursor.previousDirection;
            const bool atStart=following?direction>0:direction<0;
            neighbor=atStart?0:static_cast<int32_t>(navigation.sourceSections[index].nodeCount)-2;
        }
        AerialSourceProjection candidate{};const auto node=static_cast<uint32_t>(neighbor);
        const double distance=sourceAirProjectSection(navigation,static_cast<uint32_t>(index),point,horizontal,candidate,node,node);
        if(distance<best) {best=distance;out=candidate;}
    }
    return best;
}
}

void aerialNavigationSourceCursorReset(AerialSourceCursor* cursor)
{
    if(cursor)*cursor={-1,0,-1,0,0,0.0f,-1,0};
}

int32_t aerialNavigationSourceCursorValid(const AerialNavigation* navigation,const AerialSourceCursor* cursor)
{
    static_assert(sizeof(AerialSourceCursor)==32,"Native replay air cursor must remain32 bytes");
    if(!cursor || !sourceAirSection(navigation,cursor->currentSection) ||
        !sourceAirDirection(cursor->currentDirection) || cursor->currentSegment<0 ||
        static_cast<uint32_t>(cursor->currentSegment)+1>=navigation->sourceSections[cursor->currentSection].nodeCount ||
        !std::isfinite(cursor->fraction) || cursor->fraction<0 || cursor->fraction>1)return 0;
    for(int which=0;which<2;++which) {
        const int32_t section=which?cursor->nextSection:cursor->previousSection;
        const int32_t direction=which?cursor->nextDirection:cursor->previousDirection;
        if(section==-1) {if(direction!=0)return 0;continue;}
        if(!sourceAirSection(navigation,section) || !sourceAirDirection(direction))return 0;
        if(section==cursor->currentSection) {
            if(direction!=-cursor->currentDirection)return 0;
        } else if(!sourceAirLinked(*navigation,cursor->currentSection,section))return 0;
        if(which && navigation->sourceSections[cursor->currentSection].junctions[cursor->currentDirection>0?1:0]!=
            navigation->sourceSections[section].junctions[direction>0?0:1])return 0;
    }
    return 1;
}

int32_t aerialNavigationSourceAcquire(const AerialNavigation* navigation,const float point[3],
    const float forward[2],AerialSourceCursor* cursor)
{
    aerialNavigationSourceCursorReset(cursor);AerialSourceProjection projected{};
    if(!cursor || !forward || !aerialNavigationSourceProject(navigation,point,&projected))return 0;
    const auto& section=navigation->sourceSections[projected.section];
    const auto& a=navigation->sourceNodes[section.firstNode+projected.segment];
    const auto& b=navigation->sourceNodes[section.firstNode+projected.segment+1];
    cursor->currentSection=static_cast<int32_t>(projected.section);
    cursor->currentDirection=(b.position[0]-a.position[0])*forward[0]+(b.position[1]-a.position[1])*forward[1]>=0?1:-1;
    cursor->currentSegment=static_cast<int32_t>(projected.segment);cursor->fraction=projected.fraction;return 1;
}

int32_t aerialNavigationSourceUpdate(const AerialNavigation* navigation,const float point[3],AerialSourceCursor* cursor)
{
    if(!point || !aerialNavigationSourceCursorValid(navigation,cursor))return 0;
    // The retained sample cannot jump to a later self-crossing within the
    // same section, nor to another segment of a linked branch far away.
    AerialSourceProjection selected{};
    const double best=sourceAirProjectOwned(*navigation,*cursor,point,false,selected);
    if(best==std::numeric_limits<double>::max())return 0;
    if(static_cast<int32_t>(selected.section)!=cursor->currentSection &&
        static_cast<int32_t>(selected.section)==cursor->nextSection) {
        cursor->previousSection=cursor->currentSection;cursor->previousDirection=cursor->currentDirection;
        cursor->currentSection=cursor->nextSection;cursor->currentDirection=cursor->nextDirection;
        cursor->nextSection=-1;cursor->nextDirection=0;
    } else if(static_cast<int32_t>(selected.section)!=cursor->currentSection &&
        static_cast<int32_t>(selected.section)==cursor->previousSection) {
        const auto formerSection=cursor->currentSection,formerDirection=cursor->currentDirection;
        cursor->currentSection=cursor->previousSection;cursor->currentDirection=-cursor->previousDirection;
        // Backtracking turns the travel frame around. The section just left
        // is BEHIND this reversed current reference, not its following link.
        // Putting it in next tries to enter that old section at its far end
        // and fails the unchanged junction validation on ordinary rings.
        cursor->previousSection=formerSection;cursor->previousDirection=-formerDirection;
        cursor->nextSection=-1;cursor->nextDirection=0;
    }
    cursor->currentSegment=static_cast<int32_t>(selected.segment);cursor->fraction=selected.fraction;
    return aerialNavigationSourceCursorValid(navigation,cursor);
}

int32_t aerialNavigationSourceOwnedSample(const AerialNavigation* navigation,const AerialSourceCursor* cursor,
    const float point[2],AerialSourceProjection* out)
{
    if(!out || !point || !aerialNavigationSourceCursorValid(navigation,cursor))return 0;
    const float query[3]={point[0],point[1],0};
    return sourceAirProjectOwned(*navigation,*cursor,query,true,*out)<std::numeric_limits<double>::max();
}

int32_t aerialNavigationSourceOwnedPosition(const AerialNavigation* navigation,const AerialSourceCursor* cursor,
    const float point[3],AerialSourceProjection* out)
{
    if(!out || !point || !aerialNavigationSourceCursorValid(navigation,cursor))return 0;
    return sourceAirProjectOwned(*navigation,*cursor,point,false,*out)<std::numeric_limits<double>::max();
}

int32_t aerialNavigationSourcePlan(const AerialNavigation* navigation,AerialSourceCursor* cursor,
    const float to[3],float lookahead,AerialSourceProjection* goal)
{
    if(!aerialNavigationSourceCursorValid(navigation,cursor))return 0;
    const auto& section=navigation->sourceSections[cursor->currentSection];
    const auto& a=navigation->sourceNodes[section.firstNode+cursor->currentSegment];
    const auto& b=navigation->sourceNodes[section.firstNode+cursor->currentSegment+1];
    AerialSourceProjection first{},last{};
    sourceAirSample(*navigation,static_cast<uint32_t>(cursor->currentSection),
        a.arcDistance+(b.arcDistance-a.arcDistance)*cursor->fraction,first);
    if(!aerialNavigationSourceProject(navigation,to,&last))return 0;
    return sourceAirPlan(navigation,first,last,lookahead,goal,cursor);
}

int32_t aerialNavigationSourcePlanPursuit(const AerialNavigation* navigation,AerialSourceCursor* cursor,
    const float to[3],float lookahead,AerialSourceProjection* goal)
{
    if(!goal || !to || !std::isfinite(lookahead) || lookahead<0 ||
        !aerialNavigationSourceCursorValid(navigation,cursor) || !navigation->sourceComponents)
        return AERIAL_SOURCE_PLAN_INVALID;
    AerialSourceProjection last{};
    if(!aerialNavigationSourceProject(navigation,to,&last))return AERIAL_SOURCE_PLAN_INVALID;
    if(navigation->sourceComponents[cursor->currentSection]!=navigation->sourceComponents[last.section])
        return AERIAL_SOURCE_PLAN_UNREACHABLE;
    const auto& section=navigation->sourceSections[cursor->currentSection];
    const auto& a=navigation->sourceNodes[section.firstNode+cursor->currentSegment];
    const auto& b=navigation->sourceNodes[section.firstNode+cursor->currentSegment+1];
    AerialSourceProjection first{},plannedGoal{};
    sourceAirSample(*navigation,static_cast<uint32_t>(cursor->currentSection),
        a.arcDistance+(b.arcDistance-a.arcDistance)*cursor->fraction,first);
    auto plannedCursor=*cursor;
    if(!sourceAirPlan(navigation,first,last,lookahead,&plannedGoal,&plannedCursor) ||
        !aerialNavigationSourceCursorValid(navigation,&plannedCursor))return AERIAL_SOURCE_PLAN_INVALID;
    *cursor=plannedCursor;*goal=plannedGoal;
    return AERIAL_SOURCE_PLAN_PLANNED;
}

static int32_t sourceAirSampleTargetAtPosition(const AerialNavigation* navigation,AerialSourceCursor* cursor,
    const float position[3],float lookahead,AerialSourceProjection* goal)
{
    if(!position || !goal || !std::isfinite(lookahead) || lookahead<0 ||
        !aerialNavigationSourceCursorValid(navigation,cursor))return AERIAL_SOURCE_PLAN_INVALID;
    auto planned=*cursor;
    const auto& section=navigation->sourceSections[planned.currentSection];
    uint32_t node=0;double closest=std::numeric_limits<double>::max();
    for(uint32_t n=0;n<section.nodeCount;++n) {
        const auto& p=navigation->sourceNodes[section.firstNode+n];double squared=0;
        for(unsigned axis=0;axis<3;++axis){const double delta=double(position[axis])-p.position[axis];squared+=delta*delta;}
        if(squared<closest){closest=squared;node=n;}
    }
    const auto& first=navigation->sourceNodes[section.firstNode+node];
    const auto& ta=navigation->sourceNodes[section.firstNode+(node+1<section.nodeCount?node:node-1)];
    const auto& tb=navigation->sourceNodes[section.firstNode+(node+1<section.nodeCount?node+1:node)];
    float tangent[3];float squared=0;
    for(unsigned axis=0;axis<3;++axis){tangent[axis]=tb.position[axis]-ta.position[axis];squared+=tangent[axis]*tangent[axis];}
    float projection=0;const float magnitude=std::sqrt(squared);
    if(magnitude>0)for(unsigned axis=0;axis<3;++axis)
        projection+=(first.position[axis]-position[axis])*(tangent[axis]/magnitude);
    if(planned.currentDirection<0)projection=-projection;
    const float distance=lookahead-projection;
    // update_path_branch supplies an actual following reference even when
    // pursuit's destination lies inside the current section. sample_target
    // may look past that destination; it does not clamp to the target car.
    if(planned.nextSection<0) {
        AerialSourceProjection beginning{},dummy{};sourceAirSample(*navigation,static_cast<uint32_t>(planned.currentSection),first.arcDistance,beginning);
        if(!sourceAirContinue(*navigation,beginning,0.0f,dummy,planned))return AERIAL_SOURCE_PLAN_INVALID;
    }
    uint32_t selectedSection=static_cast<uint32_t>(planned.currentSection),selectedNode=node;
    int direction=planned.currentDirection;float travelled=0;bool following=false;
    uint32_t previousSection=selectedSection,previousNode=selectedNode;
    AerialSourceNode previous=first,selected=first;float previousWeight=0;
    if(distance>=0)for(uint32_t step=0;step<section.nodeCount+
        (planned.nextSection>=0?navigation->sourceSections[planned.nextSection].nodeCount:0);++step) {
        const auto& owner=navigation->sourceSections[selectedSection];int next=static_cast<int>(selectedNode)+direction;
        previousSection=selectedSection;previousNode=selectedNode;
        if(next<0 || static_cast<uint32_t>(next)>=owner.nodeCount) {
            if(following || planned.nextSection<0)break;
            selectedSection=static_cast<uint32_t>(planned.nextSection);direction=planned.nextDirection;following=true;
            next=direction>0?1:static_cast<int>(navigation->sourceSections[selectedSection].nodeCount)-2;
        }
        previous=selected;selectedNode=static_cast<uint32_t>(next);
        selected=navigation->sourceNodes[navigation->sourceSections[selectedSection].firstNode+selectedNode];
        travelled+=std::hypot(selected.position[0]-previous.position[0],selected.position[1]-previous.position[1]);
        if(distance<travelled) {
            float length2=0;for(unsigned axis=0;axis<3;++axis){const float delta=selected.position[axis]-previous.position[axis];length2+=delta*delta;}
            const float length=std::sqrt(length2),back=travelled-distance;
            if(back<length)previousWeight=back/length;
            break;
        }
    }
    const float selectedWeight=1.0f-previousWeight;
    goal->section=selectedSection;goal->segment=std::min(selectedNode,navigation->sourceSections[selectedSection].nodeCount-2);
    goal->fraction=selectedNode==goal->segment?0.0f:1.0f;
    if(previousWeight>0) {
        goal->segment=direction>0?selectedNode-1:selectedNode;
        goal->fraction=direction>0?selectedWeight:previousWeight;
    }
    const auto& goalOwner=navigation->sourceSections[selectedSection];
    const auto& lower=navigation->sourceNodes[goalOwner.firstNode+goal->segment];
    const auto& upper=navigation->sourceNodes[goalOwner.firstNode+goal->segment+1];
    goal->arcDistance=lower.arcDistance+(upper.arcDistance-lower.arcDistance)*goal->fraction;
    goal->speed=previous.speed*previousWeight+selected.speed*selectedWeight;
    for(unsigned axis=0;axis<3;++axis) {
        const float a=previous.position[axis]*previousWeight,b=selected.position[axis]*selectedWeight;
        goal->position[axis]=a+b;
    }
    // sample_section_pose's preference is a lateral centre offset. Keep its
    // original node basis before blending; reverse does not negate it.
    const auto offset=[&](const AerialSourceNode& value,uint32_t owner,uint32_t index,float weight) {
        const auto& s=navigation->sourceSections[owner];
        const auto& a=navigation->sourceNodes[s.firstNode+(index+1<s.nodeCount?index:index-1)];
        const auto& b=navigation->sourceNodes[s.firstNode+(index+1<s.nodeCount?index+1:index)];
        const float dx=b.position[0]-a.position[0],dy=b.position[1]-a.position[1],length=std::hypot(dx,dy);
        if(length>0){goal->position[0]+=weight*value.preference*dy/length;goal->position[1]-=weight*value.preference*dx/length;}
    };
    offset(selected,selectedSection,selectedNode,selectedWeight);
    if(previousWeight>0)offset(previous,previousSection,previousNode,previousWeight);
    *cursor=planned;return AERIAL_SOURCE_PLAN_PLANNED;
}

int32_t aerialNavigationSourcePlanPursuitAtPosition(const AerialNavigation* navigation,AerialSourceCursor* cursor,
    const float position[3],const float to[3],float lookahead,AerialSourceProjection* goal)
{
    if(!position || !aerialNavigationSourceCursorValid(navigation,cursor))return AERIAL_SOURCE_PLAN_INVALID;
    auto planned=*cursor;AerialSourceProjection current{};
    if(sourceAirProjectSection(*navigation,static_cast<uint32_t>(planned.currentSection),position,false,current)==
        std::numeric_limits<double>::max())return AERIAL_SOURCE_PLAN_INVALID;
    planned.currentSegment=static_cast<int32_t>(current.segment);planned.fraction=current.fraction;
    AerialSourceProjection ignored{};
    const auto status=aerialNavigationSourcePlanPursuit(navigation,&planned,to,lookahead,&ignored);
    if(status!=AERIAL_SOURCE_PLAN_PLANNED)return status;
    const auto sampled=sourceAirSampleTargetAtPosition(navigation,&planned,position,lookahead,goal);
    if(sampled==AERIAL_SOURCE_PLAN_PLANNED)*cursor=planned;
    return sampled;
}

int32_t aerialNavigationSourceFlightLookahead(const AerialNavigation* navigation,const AerialSourceCursor* cursor,
    const float position[3],float lookahead,AerialSourceProjection* goal)
{
    if(!cursor)return 0;
    auto retained=*cursor;
    return sourceAirSampleTargetAtPosition(navigation,&retained,position,lookahead,goal)==AERIAL_SOURCE_PLAN_PLANNED;
}
