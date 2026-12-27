#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

namespace tracking {
constexpr uint32_t max_age_us = 500000;
struct Box { float x1, y1, x2, y2, confidence; };
// Inverse resize/crop/letterbox: detector = source * scale + padding.
inline Box map_box(Box b, float sx, float sy, float px, float py, float w, float h) {
    b.x1 = std::clamp((b.x1-px)/sx, 0.f, w);
    b.x2 = std::clamp((b.x2-px)/sx, 0.f, w);
    b.y1 = std::clamp((b.y1-py)/sy, 0.f, h);
    b.y2 = std::clamp((b.y2-py)/sy, 0.f, h);
    return b;
}
struct Result {
    uint32_t session=0, sequence=0, target=0;
    uint64_t capture_us=0;
    float x=0, y=0, confidence=0;
    bool visible=false;
};
class Tracker {
    Box previous_{};
    uint32_t id_=0, next_=0;
public:
    void reset() { id_=0; }
    const Box& selected_box() const { return previous_; }
    Result select(const std::vector<Box>& boxes, float w, float h, float threshold) {
        const Box* best=nullptr;
        float best_score=-1;
        bool associated=false;
        if (id_) for (const auto& b: boxes) {
            if (!valid(b, threshold, w, h)) continue;
            float iw=std::max(0.f,std::min(b.x2,previous_.x2)-std::max(b.x1,previous_.x1));
            float ih=std::max(0.f,std::min(b.y2,previous_.y2)-std::max(b.y1,previous_.y1));
            float intersection=iw*ih;
            float area=(b.x2-b.x1)*(b.y2-b.y1)+(previous_.x2-previous_.x1)*(previous_.y2-previous_.y1)-intersection;
            float iou=area>0 ? intersection/area:0;
            float dx=((b.x1+b.x2)-(previous_.x1+previous_.x2))/(2*w);
            float dy=((b.y1+b.y2)-(previous_.y1+previous_.y2))/(2*h);
            float distance=std::sqrt(dx*dx+dy*dy);
            float score=iou-distance;
            if ((iou>=0.15f || distance<=0.15f) && score>best_score) {
                best=&b; best_score=score; associated=true;
            }
        }
        if (!best) for (const auto& b: boxes) {
            if (valid(b,threshold,w,h) && (!best || b.confidence>best->confidence)) best=&b;
        }
        Result r;
        if (!best) { reset(); return r; }
        if (!associated) { if (++next_==0) ++next_; id_=next_; }
        previous_=*best;
        r.target=id_; r.visible=true; r.confidence=best->confidence;
        r.x=std::clamp((best->x1+best->x2-w)/w,-1.f,1.f);
        r.y=std::clamp((best->y1+best->y2-h)/h,-1.f,1.f);
        return r;
    }
private:
    static bool valid(const Box& b,float t,float w,float h) {
        // A box clipped to every image edge has no usable target center.
        if (b.x1 <= 0 && b.y1 <= 0 && b.x2 >= w-1 && b.y2 >= h-1) return false;
        return std::isfinite(b.x1)&&std::isfinite(b.x2)&&std::isfinite(b.y1)&&std::isfinite(b.y2)&&
            std::isfinite(b.confidence)&&b.confidence>=t&&b.confidence<=1&&b.x2>b.x1&&b.y2>b.y1;
    }
};
inline uint32_t crc32(const uint8_t* p, size_t n) {
    uint32_t c=0xffffffff;
    while(n--) { c^=*p++; for(int i=0;i<8;++i) c=(c>>1)^(0xedb88320u & (0u-(c&1))); }
    return ~c;
}
inline bool encode(const Result& r,uint64_t now,std::array<uint8_t,48>& b) {
    if(now<r.capture_us || now-r.capture_us>max_age_us) return false;
    b.fill(0);
    auto put=[&](size_t offset,uint64_t v,size_t n) { for(size_t i=0;i<n;++i) b[offset+i]=uint8_t(v>>(8*i)); };
    auto fp=[&](size_t offset,float v) { uint32_t bits; static_assert(sizeof(v)==4); std::memcpy(&bits,&v,4); put(offset,bits,4); };
    b[0]='R'; b[1]='S'; b[2]=1; b[3]=r.visible?1:0;
    put(4,r.session,4); put(8,r.sequence,4); put(12,r.target,4); put(16,r.capture_us,8);
    put(24,now-r.capture_us,4); fp(28,r.x); fp(32,r.y); fp(36,r.confidence);
    put(44,crc32(b.data(),44),4); return true;
}
// Only fresh increasing driver timestamps become observations. Reset requires a new session.
class Observations {
    uint64_t last_=0;
    uint32_t session_, sequence_=0;
public:
    explicit Observations(uint32_t session):session_(session) {}
    bool stamp(Result& r,uint64_t capture,uint64_t now) {
        if (!capture || capture<=last_ || capture>now) return false;
        last_=capture; r.capture_us=capture; r.session=session_; r.sequence=++sequence_; return true;
    }
};
} // namespace tracking
