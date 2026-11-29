#include "check.hpp"
#include <cstdio>
#include <filesystem>
#include <string>
#include <vector>

// ---------------------------------------------------------------------------
// mobius-check — the library's check: a scene run without a window, its
// timeline printed and its moments saved to a PNG (check.hpp).
//
//   mobius-check [scene.json] out.png [--gpu [--profile]]
//                                     (--gpu: the physics on the GPU,
//                                     OpenGL 4.3; --profile: each of its
//                                     programs timed)
//
// Without a scene: assets/scenes/wormhole.json. Scenes and surfaces are
// read from assets, found beside the program or in the folder it starts in.
// ---------------------------------------------------------------------------
int main(int argc, char **argv)
{
    namespace fs = std::filesystem;
    std::string assets = "assets";
    if (!fs::exists(assets))
        assets = (fs::path(argv[0]).parent_path() / "assets").string();
    const std::string surfaces = assets + "/surfaces", defaultScene = assets + "/scenes/wormhole.json";

    bool gpu = false, profile = false;
    std::vector<std::string> files;
    for (int i = 1; i < argc; i++)
    {
        const std::string a = argv[i];
        if (a == "--gpu")
            gpu = true;
        else if (a == "--profile")
            profile = true;
        else
            files.push_back(a);
    }
    if (files.size() == 1 || files.size() == 2)
    {
        const std::string scene = files.size() == 2 ? files[0] : defaultScene, png = files.back();
        return runCheck(scene, surfaces, png, gpu, profile) ? 0 : 1;
    }
    fprintf(stderr, "usage: %s [scene.json] out.png [--gpu [--profile]]\n", argv[0]);
    return 1;
}
