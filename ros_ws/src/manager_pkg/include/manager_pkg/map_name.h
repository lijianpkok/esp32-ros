#pragma once
#include <string>

inline bool validMapName(const std::string &name)
{
    if (name.empty() || name.size() > 64) return false;
    for (unsigned char c : name) {
        if (!((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') ||
              (c >= '0' && c <= '9') || c == '_' || c == '-')) return false;
    }
    return true;
}
