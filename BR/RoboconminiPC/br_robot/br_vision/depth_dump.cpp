// Doc depth Astra bang OpenNI2 (C++) va day khung ra stdout. Thay cho thu vien Python 'openni' (bi loi bo nho).
// Moi khung: uint32 width, uint32 height, roi width*height uint16 (mm).
#include <OpenNI.h>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>
#include <unistd.h>

using namespace openni;

static bool write_all(int fd, const void* p, size_t n) {
    const char* c = static_cast<const char*>(p);
    while (n) {
        ssize_t w = write(fd, c, n);
        if (w <= 0) return false;
        c += w;
        n -= static_cast<size_t>(w);
    }
    return true;
}

int main() {
    int out = dup(1);   // giu stdout that de gui khung
    dup2(2, 1);         // moi thu in cua thu vien -> stderr

    if (OpenNI::initialize() != STATUS_OK) {
        fprintf(stderr, "depth_dump: initialize loi: %s\n", OpenNI::getExtendedError());
        return 1;
    }
    Device dev;
    if (dev.open(ANY_DEVICE) != STATUS_OK) {
        fprintf(stderr, "depth_dump: khong mo duoc thiet bi: %s\n", OpenNI::getExtendedError());
        return 1;
    }
    VideoStream ds;
    if (ds.create(dev, SENSOR_DEPTH) != STATUS_OK) {
        fprintf(stderr, "depth_dump: khong tao duoc depth stream: %s\n", OpenNI::getExtendedError());
        return 1;
    }
    VideoMode vm;
    vm.setResolution(640, 480);
    vm.setFps(30);
    vm.setPixelFormat(PIXEL_FORMAT_DEPTH_1_MM);
    if (ds.setVideoMode(vm) != STATUS_OK)
        fprintf(stderr, "depth_dump: CANH BAO khong dat duoc 640x480 1mm, dung che do mac dinh\n");
    ds.setMirroringEnabled(false);          // khop voi anh mau UVC (khong lat guong)
    if (ds.start() != STATUS_OK) {
        fprintf(stderr, "depth_dump: start loi: %s\n", OpenNI::getExtendedError());
        return 1;
    }
    fprintf(stderr, "depth_dump: bat dau doc depth\n");

    VideoFrameRef fr;
    std::vector<uint16_t> buf;
    bool first = true;
    while (true) {
        if (ds.readFrame(&fr) != STATUS_OK || !fr.isValid()) continue;
        int w = fr.getWidth(), h = fr.getHeight(), stride = fr.getStrideInBytes();
        const uint8_t* data = static_cast<const uint8_t*>(fr.getData());
        buf.resize(static_cast<size_t>(w) * h);
        for (int y = 0; y < h; ++y)
            memcpy(&buf[static_cast<size_t>(y) * w], data + static_cast<size_t>(y) * stride, static_cast<size_t>(w) * 2);
        if (fr.getVideoMode().getPixelFormat() == PIXEL_FORMAT_DEPTH_100_UM)
            for (auto& v : buf) v = static_cast<uint16_t>(v / 10);   // 0.1 mm -> mm
        if (first) {
            first = false;
            fprintf(stderr, "depth_dump: khung dau %dx%d\n", w, h);
        }
        uint32_t hdr[2] = {static_cast<uint32_t>(w), static_cast<uint32_t>(h)};
        if (!write_all(out, hdr, 8) || !write_all(out, buf.data(), buf.size() * 2)) break;
    }
    _exit(0);   // bo qua don dep thu vien (de gay crash)
}
