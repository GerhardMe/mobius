#include "check.hpp"
#include <cstdio>
#include <filesystem>
#include <string>
#include <vector>

// ---------------------------------------------------------------------------
// mobius-check — the library's check: a scene run without a window, its
// timeline printed and its moments saved to a PNG (check.hpp).
//
//   mobius-check [scene.json] out.png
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

    bool skins = false;
    std::vector<std::string> files;
    for (int i = 1; i < argc; i++)
    {
        const std::string a = argv[i];
        if (a == "--skins")
            skins = true;
        else if (a.rfind("--", 0) == 0)
        {
            fprintf(stderr, "unknown flag %s\n", a.c_str());
            return 1;
        }
        else
            files.push_back(a);
    }
    if (skins && files.size() == 1)
        return runSkinCheck(files[0], surfacesFor(files[0])) ? 0 : 1;
    if (files.size() == 1 || files.size() == 2)
    {
        const std::string scene = files.size() == 2 ? files[0] : defaultScene, png = files.back();
        return runCheck(scene, surfacesFor(scene), png) ? 0 : 1;
    }
    fprintf(stderr, "usage: %s [scene.json] out.png | scene.json --skins\n", argv[0]);
    return 1;
}
