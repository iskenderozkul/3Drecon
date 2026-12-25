// Standalone NDK test. Run on x86_64 without Tango so the TSDF path is deterministic.
#include "core/engine.h"
#include "core/mesh_selftest.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <thread>
#include <vector>

using namespace std::chrono_literals;
using recon::Engine;

namespace {
void check(bool ok, const char* message) {
    if (ok) return;
    std::fprintf(stderr, "FAIL: %s\n", message);
    std::exit(1);
}

template<class Predicate>
void waitUntil(Predicate ready) {
    const auto deadline = std::chrono::steady_clock::now() + 10s;
    while (!ready()) {
        check(std::chrono::steady_clock::now() < deadline, "worker timed out");
        std::this_thread::sleep_for(2ms);
    }
}

void submit(Engine& engine, int index, float x, bool withDepth = true, uint16_t depthMm = 1800) {
    recon::FrameInput f;
    f.tracking = f.depthApiActive = true;
    f.tx = x;
    f.timestampNs = f.depthTimestampNs = 1000000000LL + index * 33000000LL;
    f.width = 320;
    f.height = 240;
    f.K = {280, 280, 159.5f, 119.5f, 320, 240};
    f.y.assign(320 * 240, 128);
    f.u.assign(160 * 120, 128);
    f.v = f.u;
    if (withDepth) {
        f.depthWidth = 160;
        f.depthHeight = 120;
        f.Kdepth = {140, 140, 79.5f, 59.5f, 160, 120};
        f.depthMm.assign(160 * 120, depthMm);
    }
    const int before = engine.framesProcessed();
    engine.submitFrame(std::move(f));
    waitUntil([&] { return engine.framesProcessed() > before; });
}

void testRelocalization() {
    Engine engine;
    engine.setScanning(true);
    submit(engine, 0, 0.f, false);
    submit(engine, 1, 1.f, false);
    check(engine.interruption() == Engine::Interruption::None, "empty scan should auto-reset");
    for (int i = 2; i < 16; ++i) submit(engine, i, 1.f);
    check(engine.exportMesh("before.obj", "OBJ"), "baseline OBJ export");
    // The tracker's world shifts by a metre but the phone still sees the same
    // wall: the scan goes on, and the correction undoes the shift.
    for (int i = 16; i < 24; ++i) submit(engine, i, 2.f);
    check(engine.interruption() == Engine::Interruption::None, "a recognised place must not stop the scan");
    check(std::abs(engine.mapCorrection().shift.x + 1.f) < 0.05f, "correction must undo the jump");
    // Now it jumps somewhere that does not fit the model at all.
    for (int i = 24; i < 40; ++i) submit(engine, i, 3.5f, true, 3600);
    check(engine.interruption() == Engine::Interruption::Relocalized, "expected scan protection");
    // The display mesh is published in the background; let it catch up.
    std::this_thread::sleep_for(500ms);
    const auto original = engine.mesh();
    check(original && !original->indices.empty(), "expected a wall");
    check(engine.exportMesh("kept.ply", "PLY"), "export after interruption");
    engine.setScanning(false);
    engine.setScanning(true);
    for (int i = 40; i < 46; ++i) submit(engine, i, 3.5f);
    check(engine.mesh() == original, "later poses changed the protected scan");
    check(!engine.exportMesh("/dev/full", "PLY"), "write error reported as success");
    check(engine.exportMesh("after.ply", "PLY"), "retry after failed export");
    check(engine.exportMesh("after.glb", "GLB"), "GLB export");
    {
        std::ifstream glb("after.glb", std::ios::binary);
        uint32_t head[5] = {};
        glb.read(reinterpret_cast<char*>(head), sizeof(head));
        glb.seekg(0, std::ios::end);
        check(head[0] == 0x46546C67u && head[1] == 2u && head[4] == 0x4E4F534Au &&
                  head[2] == static_cast<uint32_t>(glb.tellg()) && head[2] % 4 == 0,
              "GLB header must match the file");
    }
    auto faceLine = [](const char* path) {
        std::ifstream file(path);
        std::string line;
        while (std::getline(file, line) && line.rfind("element face ", 0) != 0) {}
        return line;
    };
    check(faceLine("kept.ply").size() > 13 && faceLine("kept.ply") == faceLine("after.ply"),
          "saved geometry changed");
    engine.reset();
    waitUntil([&] { return engine.interruption() == Engine::Interruption::None; });
    check(engine.triangleCount() == 0, "explicit reset did not clear mesh");
    submit(engine, 46, 3.5f);
    check(engine.keyframeCount() == 1, "new scan did not resume");
}

void testConcurrentVersions() {
    std::vector<uint32_t> ids(20000);
    auto generate = [&](int offset) {
        for (int i = offset; i < static_cast<int>(ids.size()); i += 2) {
            ids[i] = recon::nextStaticMeshVersion();
        }
    };
    std::thread writer(generate, 0);
    generate(1);
    writer.join();
    std::sort(ids.begin(), ids.end());
    check(ids.front() && std::adjacent_find(ids.begin(), ids.end()) == ids.end(),
          "duplicate or zero static mesh version");
}
}  // namespace

int main() {
    testConcurrentVersions();
    testRelocalization();
    std::puts("PASS: mesh versions, relocalization, OBJ/PLY export, write failure, reset");
    std::puts(recon::runMeshSelfTest().c_str());
}
