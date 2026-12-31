// packs the charts of an atlas OBJ with xatlas (AddUvMesh): repack in.obj out.obj
#include "xatlas.h"
#include <cstdio>
#include <fstream>
#include <sstream>
#include <vector>
#include <string>
#include <algorithm>
int main(int c,char**a){std::ifstream in(a[1]);std::string l;std::vector<std::string> V,FL;std::vector<float> uv;std::vector<uint32_t> ix;std::vector<int> fv;
 while(std::getline(in,l)){ if(!l.compare(0,2,"v "))V.push_back(l); else if(!l.compare(0,3,"vt ")){std::istringstream s(l.substr(3));double x,y;s>>x>>y;uv.push_back(x*1000);uv.push_back(y*1000);} else if(!l.compare(0,2,"f ")){std::istringstream s(l.substr(2));std::string t;while(s>>t){size_t p=t.find('/');fv.push_back(atoi(t.c_str()));ix.push_back(atoi(t.c_str()+p+1)-1);}}}
 auto*at=xatlas::Create();xatlas::UvMeshDecl d;d.vertexUvData=uv.data();d.vertexStride=8;d.vertexCount=uv.size()/2;d.indexData=ix.data();d.indexCount=ix.size();d.indexFormat=xatlas::IndexFormat::UInt32;
 if(xatlas::AddUvMesh(at,d)!=xatlas::AddMeshError::Success){puts("{\"status\":\"add\"}");return 1;}
 xatlas::ComputeCharts(at);xatlas::PackOptions p;p.resolution=1024;p.padding=4;p.bilinear=true;xatlas::PackCharts(at,p);
 if(at->atlasCount!=1){puts("{\"status\":\"multi\"}");return 1;} auto&m=at->meshes[0];double s=std::max(1024.0,(double)std::max(at->width,at->height));
 std::ofstream o(a[2]);o.precision(9);for(auto&v:V)o<<v<<"\n";for(uint32_t i=0;i<m.vertexCount;i++)o<<"vt "<<m.vertexArray[i].uv[0]/s<<" "<<m.vertexArray[i].uv[1]/s<<"\n";
 for(uint32_t i=0;i<m.indexCount;i+=3){o<<"f";for(int k=0;k<3;k++)o<<" "<<fv[i+k]<<"/"<<m.indexArray[i+k]+1;o<<"\n";}
 printf("{\"status\":\"ok\",\"charts\":%u}\n",at->chartCount);}
