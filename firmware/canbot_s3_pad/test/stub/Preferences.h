#pragma once
#include <map>
#include <string>
#include <vector>
struct Preferences { static std::map<std::string,std::vector<uint8_t>> m; static std::map<std::string,int> mi;
  void begin(const char*,bool){}
  size_t getBytes(const char*k, void*d, size_t n){ auto it=m.find(k); if(it==m.end()||it->second.size()!=n) return 0; memcpy(d,it->second.data(),n); return n;}
  size_t putBytes(const char*k, const void*d, size_t n){ m[k].assign((const uint8_t*)d,(const uint8_t*)d+n); return n;}
  int getInt(const char*k,int def){ return mi.count(k)?mi[k]:def;} void putInt(const char*k,int v){mi[k]=v;} };
