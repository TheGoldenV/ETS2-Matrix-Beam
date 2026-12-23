// Reads a map-rule block with the game plugin's own reader (core.h read_roads) and prints what it got, for MapTests:
//   roads_check.exe <shared memory name>   ->   "<state> judged=<n> ids=<id> <id> ..."
#define NOMINMAX
#include <cstring>
#include <windows.h>
#include <cstdio>
#include "../../standalone/core.h"

int main(int argc, char **argv) {
    if (argc < 2) return 2;
    if (!strcmp(argv[1], "truck") && argc >= 4) {  // the truck lock, as the DLL judges it: prints 1 for a Scania S
        printf("%d\n", mx::is_scania_s(argv[2], argv[3]) ? 1 : 0);
        return 0;
    }
    HANDLE h = OpenFileMappingA(FILE_MAP_READ, FALSE, argv[1]);
    const uint8_t *v = h ? static_cast<const uint8_t *>(MapViewOfFile(h, FILE_MAP_READ, 0, 0, mx::kRoadsBytes)) : nullptr;
    std::vector<int> skip;
    uint32_t judged = 0;
    mx::RoadsState st = mx::read_roads(v, GetTickCount64(), mx::kRoadsStaleMs, skip, &judged);
    printf("%s judged=%u ids=", mx::roads_state_name(st), judged);
    for (size_t i = 0; i < skip.size(); i++) printf(i ? " %d" : "%d", skip[i]);
    printf("\n");
    return 0;
}
