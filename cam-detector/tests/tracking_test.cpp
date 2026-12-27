#include "tracking.hpp"
#include <cassert>
#include <fstream>
#include <iterator>
int main(int argc,char** argv) {
    using namespace tracking;
    assert(crc32(reinterpret_cast<const uint8_t*>("123456789"),9)==0xcbf43926);
    Tracker t;
    auto center=t.select({{40,40,60,60,.8f}},100,100,.4f);
    assert(center.visible && center.target && center.x==0 && center.y==0);
    auto same=t.select({{0,0,10,10,.9f},{41,40,61,60,.7f}},100,100,.4f);
    assert(same.target==center.target);
    auto loss=t.select({},100,100,.4f);
    assert(!loss.visible && loss.target==0 && loss.confidence==0 && loss.x==0 && loss.y==0);
    assert(t.select({{40,40,60,60,.8f}},100,100,.4f).target!=center.target);
    for(auto b: std::vector<Box>{{90,40,110,60,.8f},{-10,40,10,60,.8f},{40,-10,60,10,.8f},{40,90,60,110,.8f}}) {
        auto r=t.select({b},100,100,.4f);
        assert(r.x==(b.x1==90?1:b.x1==-10?-1:0));
        assert(r.y==(b.y1==90?1:b.y1==-10?-1:0));
    }
    auto mapped=map_box({0,20,240,220,.8f},2,2,20,20,100,100);
    assert(mapped.x1==0 && mapped.y1==0 && mapped.x2==100 && mapped.y2==100);
    auto switched=t.select({{0,0,10,10,.9f}},100,100,.4f);
    assert(switched.target!=same.target);
    Tracker switching;
    auto first=switching.select({{0,0,10,10,.8f}},100,100,.4f);
    auto other=switching.select({{90,90,100,100,.8f}},100,100,.4f);
    assert(first.target!=other.target);
    assert(!switching.select({{90,90,100,100,.39f}},100,100,.4f).visible);
    Tracker clipping;
    const Box full_frame{0,0,239,239,.9f};
    const Box off_center{150,20,210,220,.6f};
    assert(!clipping.select({full_frame},240,240,.4f).visible);
    auto localized=clipping.select({full_frame,off_center},240,240,.4f);
    assert(localized.visible && localized.x==.5f);
    assert(clipping.select({full_frame,off_center},240,240,.4f).target==localized.target);
    assert(!clipping.select({full_frame},240,240,.4f).visible);
    Observations observations(0x12345678);
    Result r=center;
    assert(observations.stamp(r,1000000,1100000) && r.sequence==1);
    assert(!observations.stamp(r,1000000,1100000));
    assert(!observations.stamp(r,1200000,1100000));
    loss={}; assert(observations.stamp(loss,1000001,1100000) && loss.sequence==2);
    std::array<uint8_t,48> b;
    assert(encode(loss,1100001,b) && b[3]==0 && b[8]==2);
    for(int i=12;i<16;++i) assert(b[i]==0);
    for(int i=28;i<44;++i) assert(b[i]==0);
    assert(encode(r,1500000,b));
    assert(!encode(r,1500001,b)); assert(!encode(r,999999,b));
    r={0x12345678,0x90abcdef,0x10203040,0x0102030405060708ULL,.5f,-.25f,.75f,true};
    assert(encode(r,r.capture_us+123456,b));
    std::ifstream fixture(argv[1],std::ios::binary);
    std::vector<uint8_t> expected((std::istreambuf_iterator<char>(fixture)),{});
    assert(expected.size()==48 && std::equal(b.begin(),b.end(),expected.begin()));
    assert(b[0]=='R' && b[1]=='S' && b[2]==1 && b[3]==1);
    assert(b[4]==0x78 && b[8]==0xef && b[12]==0x40 && b[16]==8 && b[23]==1);
    assert(b[24]==0x40 && b[25]==0xe2 && b[26]==1 && b[27]==0);
    assert(b[28]==0 && b[31]==0x3f && b[35]==0xbe && b[39]==0x3f);
}
