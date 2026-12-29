// SPDX-License-Identifier: GPL-2.0
// Count the ordered tag and length layouts of the TLV sets the family hands down.
// LayoutCensus keeps up to 32 distinct layouts, the distinct values of the HT field
// (TLV 7) and of the VHT field (TLV 17), and for each entry of the tree field (TLV 20)
// whether it names us, zero or another. Only capability octets and classes are kept,
// never an address. TemplateCensus is the form for SET 151 descriptors; AwdlMif.hpp uses
// a wider one for the master indication. Included by AwdlMif.hpp and AwdlPeerInput.hpp.
#pragma once
#include "AwdlPrediction.hpp"

namespace awdl_tx {
// The independent MI census retains up to 32 ordered fields.
template<unsigned fieldsPerRow> struct LayoutCensus {
    struct Row {
        uint32_t count, fields, headers[fieldsPerRow]; // each entry is length << 8 | tag
    };
    Row rows[32]{};
    uint32_t used = 0, malformed = 0, overflow = 0;

    // Only capability bytes and per-position classifications leave
    // the lock. Ignore partial layouts before committing any value evidence.
    struct HtRow { uint32_t count; uint8_t bytes[5], reserved[3]; };
    HtRow ht[16]{};
    unsigned htUsed = 0;
    uint32_t htOverflow = 0;
    // The VHT element the family carries in TLV 17, as distinct values.
    struct VhtRow { uint32_t count; uint8_t bytes[14], reserved[2]; };
    VhtRow vht[4]{};
    unsigned vhtUsed = 0;
    uint32_t vhtOverflow = 0;
    // TLV 7 in every length the family may write, as distinct values with their length.
    // A value outside these lengths is counted only. Capability octets, never an address.
    static constexpr unsigned htShortest = 3, htLongest = 16;
    struct HtValueRow { uint32_t count; uint8_t length, bytes[htLongest], reserved[3]; };
    HtValueRow htValues[8]{};
    unsigned htValuesUsed = 0;
    uint32_t htValuesOverflow = 0, htOtherLength = 0;
    // Values the frame builders refuse: shorter than five octets, or not led by two zero octets.
    uint32_t htRefused = 0;
    uint32_t tree[2304/6][3]{}; // self, zero, other
    unsigned treeUsed = 0;
    void values(const uint8_t *p, const Row &sample, const uint8_t *vif) {
        const uint8_t zero[6]{};
        for (unsigned i = 0; i < sample.fields; ++i) {
            const auto tag = p[0];
            const auto length = sample.headers[i] >> 8;
            p += 3;
            if (tag == 7 && length == 5) {
                unsigned j = 0;
                while (j < htUsed && memcmp(ht[j].bytes,p,5)) ++j;
                if (j == sizeof(ht)/sizeof(ht[0])) awdl_prediction::increment(htOverflow);
                else {
                    if (j == htUsed) { memcpy(ht[j].bytes,p,5); ++htUsed; }
                    awdl_prediction::increment(ht[j].count);
                }
            }
            if (tag == 7) {
                if (length < 5 || p[0] || p[1]) awdl_prediction::increment(htRefused);
                if (length < htShortest || length > htLongest) awdl_prediction::increment(htOtherLength);
                else {
                    unsigned j = 0;
                    while (j < htValuesUsed && (htValues[j].length != length || memcmp(htValues[j].bytes,p,length))) ++j;
                    if (j == sizeof(htValues)/sizeof(htValues[0])) awdl_prediction::increment(htValuesOverflow);
                    else {
                        if (j == htValuesUsed) {
                            htValues[j].length = uint8_t(length);
                            memcpy(htValues[j].bytes,p,length);
                            ++htValuesUsed;
                        }
                        awdl_prediction::increment(htValues[j].count);
                    }
                }
            }
            if (tag == 17 && length == 14) {
                unsigned j = 0;
                while (j < vhtUsed && memcmp(vht[j].bytes,p,14)) ++j;
                if (j == sizeof(vht)/sizeof(vht[0])) awdl_prediction::increment(vhtOverflow);
                else {
                    if (j == vhtUsed) { memcpy(vht[j].bytes,p,14); ++vhtUsed; }
                    awdl_prediction::increment(vht[j].count);
                }
            }
            if (tag == 20 && length % 6 == 0) {
                const unsigned entries = length/6;
                for (unsigned j = 0; j < entries; ++j) {
                    const auto *entry = p+6*j;
                    const unsigned kind = !memcmp(entry,zero,6) ? 1 :
                        vif && !memcmp(entry,vif,6) ? 0 : 2;
                    awdl_prediction::increment(tree[j][kind]);
                }
                if (entries > treeUsed) treeUsed = entries;
            }
            p += length;
        }
    }
    void observe(const uint8_t *p, size_t n, const uint8_t *vif = nullptr) {
        const auto *begin = p;
        if (!p || !n || n > 2304) { awdl_prediction::increment(malformed); return; }
        Row sample{};
        while (n) {
            if (n < 3) { awdl_prediction::increment(malformed); return; }
            const unsigned length = awdl_prediction::u16(p+1);
            if (length > n-3) { awdl_prediction::increment(malformed); return; }
            if (sample.fields == fieldsPerRow) { awdl_prediction::increment(overflow); return; }
            sample.headers[sample.fields++] = (length << 8) | p[0];
            n -= length+3;
            p += length+3;
        }
        values(begin,sample,vif);
        for (unsigned i = 0; i < used; ++i) {
            if (sample.fields == rows[i].fields &&
                !memcmp(sample.headers,rows[i].headers,sample.fields*sizeof(uint32_t))) {
                awdl_prediction::increment(rows[i].count);
                return;
            }
        }
        if (used == 32) { awdl_prediction::increment(overflow); return; }
        sample.count = 1;
        rows[used++] = sample;
    }
};
using TemplateCensus = LayoutCensus<12>;
}
