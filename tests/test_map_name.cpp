#include "manager_pkg/map_name.h"
#include <cassert>
#include <string>

int main()
{
    for (const std::string &name : {"stage6-real-driven-map", "Room_2", "a", "A-Z_09"})
        assert(validMapName(name));
    assert(validMapName(std::string(64, 'a')));
    assert(!validMapName(std::string(65, 'a')));
    for (const std::string &name : {"", "../map", "map.yaml", "a/b", "a\\b", "a;b", "$(id)",
                                     "a b", "-x\n", "\xc3\xa9", "*"})
        assert(!validMapName(name));
    assert(!validMapName(std::string("a\0b",3)));
}
