/* Standalone stress test for the pinned detector. No camera or robot. */
#include "apriltag.h"
#include "tag36h11.h"
#include "common/workerpool.h"
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

void cv_enable_tag_recovery(apriltag_detector_t *, int);
int cv_recovery_matches(apriltag_detector_t *);

static void count(void *index)
{
    int *v = index;
    (*v)++;
}

static void steps(int threads)
{
    workerpool_t *pool = workerpool_create(threads);
    assert(pool && workerpool_get_nthreads(pool) == threads);
    int calls[113];
    for (int i = 0; i < 192; ++i) {
        memset(calls, 0, sizeof(calls));
        int n = i % 114;
        for (int j = 0; j < n; ++j)
            workerpool_add_task(pool, count, &calls[j]);
        workerpool_run(pool);
        for (int j = 0; j < 113; ++j)
            assert(calls[j] == (j < n));
    }
    workerpool_destroy(pool);
}

int main(void)
{
    uint32_t seed = 1086;
    for (int round = 0; round < 24; ++round) {
        int threads = 1 + (round % 6);
        steps(threads);
        apriltag_family_t *family = tag36h11_create();
        apriltag_detector_t *d = apriltag_detector_create();
        d->nthreads = threads;
        d->decode_sharpening = 0;
        cv_enable_tag_recovery(d, 1);
        apriltag_detector_add_family_bits(d, family, 0);
        for (int j = 0; j < 36; ++j) {
            // Exercise partial tiles on both sides of vector boundaries.
            int w = 16 + (j * 23 + round * 7) % 192, h = 16 + (j * 19 + round * 3) % 149;
            image_u8_t *image = image_u8_create_alignment(w, h, 1);
            d->quad_decimate = j % 2 == 0 ? 1.f : 2.f;
            for (int i = 0; i < w * h; ++i) {
                seed = seed * 1664525u + 1013904223u;
                image->buf[i] = j % 4 ? (uint8_t)(seed >> 24) : (uint8_t)128;
            }
            zarray_t *tags = apriltag_detector_detect(d, image);
            assert(tags && zarray_size(tags) == 0);
            assert(cv_recovery_matches(d) == 0);
            apriltag_detections_destroy(tags);
            image_u8_destroy(image);
        }
        apriltag_detector_destroy(d);
        tag36h11_destroy(family);
    }
    puts("PASS: 4608 worker batches, 864 noise and flat frames, 24 detector lifecycles");
    return 0;
}
