#include "check.hpp"
#include <cstdio>
#include <filesystem>
#include <string>
#include <vector>

// ---------------------------------------------------------------------------
// mobius-check — the library's check: a scene run without a window, its
// timeline printed and its moments saved to a PNG (check.hpp).
//
//   mobius-check [scene.json] out.png [--gpu [--profile] | --webgpu] [--no-wait]
//                [--late-reads]
//                                     (--gpu: the physics on the GPU,
//                                     OpenGL 4.3; --profile: each of its
//                                     programs timed; --webgpu: on the GPU
//                                     through WebGPU; --no-wait: the
//                                     breaks read when back, never waited
//                                     for: GpuPhysics::waitForBreaks;
//                                     --late-reads: what is printed read
//                                     from the step before's snapshot, as
//                                     a window reads: ParticleWorld::
//                                     lateReads)
//   mobius-check scene.json --skins   (the filled bodies' skins: Skin;
//                                     runSkinCheck)
//
// Without a scene: tools/data/scenes/wormhole.json (the checks' own data,
// found from the folder it starts in or beside the program). A scene's
// surfaces are in the surfaces folder beside the nearest folder up from it
// that has one (scenes/x.json, scenes/bench/x.json: ../surfaces), so a
// program's own scenes are checked as they are (the demo's).
// ---------------------------------------------------------------------------
int main(int argc, char **argv)
{
    namespace fs = std::filesystem;
    std::string data = "tools/data";
    if (!fs::exists(data))
        data = (fs::path(argv[0]).parent_path() / "tools/data").string();
    const std::string defaultScene = data + "/scenes/wormhole.json";
    auto surfacesFor = [](const std::string &scene) {
        for (fs::path dir = fs::absolute(scene).parent_path(); dir.has_parent_path() && dir != dir.parent_path();
             dir = dir.parent_path())
            if (fs::is_directory(dir.parent_path() / "surfaces"))
                return (dir.parent_path() / "surfaces").string();
        return std::string("surfaces");
    };

    bool skins = false, gpu = false, profile = false, webGpu = false, noWait = false, lateReads = false;
    std::vector<std::string> files;
    for (int i = 1; i < argc; i++)
    {
        const std::string a = argv[i];
        if (a == "--gpu")
            gpu = true;
        else if (a == "--webgpu")
            webGpu = true;
        else if (a == "--no-wait")
            noWait = true;
        else if (a == "--late-reads")
            lateReads = true;
        else if (a == "--skins")
            skins = true;
        else if (a == "--profile")
            profile = true;
        else
            files.push_back(a);
    }
    if (skins && files.size() == 1)
        return runSkinCheck(files[0], surfacesFor(files[0])) ? 0 : 1;
    if (files.size() == 1 || files.size() == 2)
    {
        const std::string scene = files.size() == 2 ? files[0] : defaultScene, png = files.back();
        return runCheck(scene, surfacesFor(scene), png, gpu, profile, webGpu, noWait, lateReads) ? 0 : 1;
    }
    fprintf(stderr, "usage: %s [scene.json] out.png [--gpu [--profile] | --webgpu] [--no-wait] [--late-reads]\n", argv[0]);
    return 1;
}
