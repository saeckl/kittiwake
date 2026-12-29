// SPDX-License-Identifier: GPL-2.0
// Bounded reader for a DNS name inside a message, and a comparison that ignores case.
// Name expands backward compression pointers and limits both the steps and the length.
// Shared by NanResolve.hpp and NanStream.hpp.
#pragma once
#include <stdint.h>
#include <string.h>
namespace nan_resolve {
inline bool equal(const uint8_t *a, const uint8_t *b, unsigned n) {
    auto fold = [](unsigned c) { return c>='A' && c<='Z' ? c+32 : c; };
    for (unsigned i=0; i<n; ++i) if (fold(a[i])!=fold(b[i])) return false;
    return true;
}
// Expand only backward DNS pointers. Bound both work and wire length.
// A compact AWDL suffix is a different namespace, never a DNS offset.
struct Name {
    uint8_t bytes[255];
    unsigned size;
    unsigned read(const uint8_t *d, unsigned n, unsigned at) {
        size=0;
        unsigned end=0;
        for (unsigned step=0; step<128 && at<n; ++step) {
            unsigned k=d[at++];
            if ((k&192)==192) {
                if (at>=n) return 0;
                unsigned pos=((k&63)<<8)+d[at];
                if (pos<12 || pos>=at-1) return 0;
                if (!end) end=at+1;
                at=pos;
                continue;
            }
            if (k>63 || k>n-at || size+k+1>sizeof(bytes)) return 0;
            memcpy(bytes+size,d+at-1,k+1);
            size+=k+1;
            at+=k;
            if (!k) return end ? end : at;
        }
        return 0;
    }
    bool same(const Name &b) const { return size==b.size && equal(bytes,b.bytes,size); }
};
}
