"""Tune a disposable, verified AprilTag 3.4.5 source tree for RK3588S."""
import hashlib
from pathlib import Path
import sys

root = Path(sys.argv[1])
quad = "apriltag_quad_thresh.c"
image = "common/image_u8.c"
pool = "common/workerpool.c"
for name, sha in {
    quad: "48cdff15c9569ebbeff7092ff49125714611fdc6ef89d3a3f3864c7b6f01fc9e",
    image: "b40a653df779cef8c836ca9acb48e15b014420a27e30a0d6e02517a5f74af7af",
    pool: "18e422b248e3a201c1d42ddf726bb0062bdff43cf204af515b0c2c7029c530b9",
}.items():
    if hashlib.sha256((root/name).read_bytes()).hexdigest() != sha:
        raise ValueError(f"Unexpected AprilTag source {name}")


def replace(name, before, after):
    path = root/name
    text = path.read_text()
    if text.count(before) != 1:
        raise ValueError(f"Unexpected match in {name}: {before}")
    path.write_text(text.replace(before, after))


# The submitting thread also processes jobs. Finish on job completion even
# when one of the little cores is busy with camera or networking work.
workers = Path(__file__).resolve().parents[1] / "native/tag_workers.c"
source = (root/pool).read_text()
(root/pool).write_text(source[:source.index("struct workerpool {")] + workers.read_text()
                       + "\n" + source[source.index("int workerpool_get_nprocs()"):])

# Keep the scalar tail for odd widths and partial tiles. Never read padding.
replace(image, "    int factor = (int) ffactor;", """    int factor = (int) ffactor;
    if (factor == 2) {
        image_u8_t *out = image_u8_create((width+1)/2, (height+1)/2);
        for (int y = 0; y < height; y += 2) {
            const uint8_t *row = im->buf + y * im->stride;
            uint8_t *dst = out->buf + (y/2) * out->stride;
            int x = 0;
            for (; x+32 <= width; x += 32)
                vst1q_u8(dst+x/2, vld2q_u8(row+x).val[0]);
            for (; x < width; x += 2)
                dst[x/2] = row[x];
        }
        return out;
    }""")
replace(quad, """    for (int tx = 0; tx < tw; tx++) {
        uint8_t max = 0, min = 255;

        for (int dy = 0; dy < tilesz; dy++) {""", """    int tx = 0;
    for (; tx+8 <= tw; tx += 8) {
        const uint8_t *row = im->buf + ty*4*s + tx*4;
        uint8x16_t a = vld1q_u8(row), b = vld1q_u8(row+16);
        uint8x16_t c = a, d = b;
        for (int dy = 1; dy < 4; ++dy) {
            uint8x16_t lo = vld1q_u8(row+dy*s), hi = vld1q_u8(row+dy*s+16);
            a = vminq_u8(a, lo); b = vminq_u8(b, hi);
            c = vmaxq_u8(c, lo); d = vmaxq_u8(d, hi);
        }
        a = vpminq_u8(a, b); c = vpmaxq_u8(c, d);
        vst1_u8(task->im_min+ty*tw+tx, vpmin_u8(vget_low_u8(a), vget_high_u8(a)));
        vst1_u8(task->im_max+ty*tw+tx, vpmax_u8(vget_low_u8(c), vget_high_u8(c)));
    }
    for (; tx < tw; tx++) {
        uint8_t max = 0, min = 255;

        for (int dy = 0; dy < tilesz; dy++) {""")
# Interior tiles admit 16 parallel 3x3 neighborhoods. The first and last
# columns and any remainder use the original clipped code below.
replace(quad, """    for (int tx = 0; tx < tw; tx++) {
        uint8_t max = 0, min = 255;

        for (int dy = -1; dy <= 1; dy++) {""", """    for (int tx = 0; tx < tw; tx++) {
        if (tx > 0 && tx + 16 < tw && ty > 0 && ty + 1 < th) {
            uint8x16_t lo = vdupq_n_u8(255), hi = vdupq_n_u8(0);
            for (int dy = -1; dy <= 1; ++dy) {
                for (int dx = -1; dx <= 1; ++dx) {
                    int i = (ty+dy)*tw + tx + dx;
                    lo = vminq_u8(lo, vld1q_u8(im_min+i));
                    hi = vmaxq_u8(hi, vld1q_u8(im_max+i));
                }
            }
            vst1q_u8(task->im_min_tmp+ty*tw+tx, lo);
            vst1q_u8(task->im_max_tmp+ty*tw+tx, hi);
            tx += 15;
            continue;
        }
        uint8_t max = 0, min = 255;

        for (int dy = -1; dy <= 1; dy++) {""")
# A non-rounding halving add implements min + floor((max-min)/2).
replace(quad, """    for (int tx = 0; tx < tw; tx++) {
        int min = im_min[ty*tw + tx];""", """    int tx = 0;
    if (min_white_black_diff >= 0 && min_white_black_diff <= 255) {
        const uint8x16_t indices = {0,0,0,0,1,1,1,1,2,2,2,2,3,3,3,3};
        for (; tx+8 <= tw; tx += 8) {
            uint8x8_t lo = vld1_u8(im_min+ty*tw+tx), hi = vld1_u8(im_max+ty*tw+tx);
            uint8x8_t mean = vhadd_u8(lo, hi);
            uint8x8_t flat = vclt_u8(vsub_u8(hi, lo), vdup_n_u8(min_white_black_diff));
            for (int i = 0; i < 8; i += 4) {
                uint8x16_t lane = vaddq_u8(indices, vdupq_n_u8(i));
                uint8x16_t threshold = vqtbl1q_u8(vcombine_u8(mean, mean), lane);
                uint8x16_t mask = vqtbl1q_u8(vcombine_u8(flat, flat), lane);
                for (int dy = 0; dy < 4; ++dy) {
                    int offset = (ty*4+dy)*s + (tx+i)*4;
                    uint8x16_t bits = vcgtq_u8(vld1q_u8(im->buf+offset), threshold);
                    vst1q_u8(threshim->buf+offset, vbslq_u8(mask, vdupq_n_u8(127), bits));
                }
            }
        }
    }
    for (; tx < tw; tx++) {
        int min = im_min[ty*tw + tx];""")
for name in (image, quad):
    path = root/name
    path.write_text("#include <arm_neon.h>\n" + path.read_text())

# Only query connected components for a possible black/white boundary.
# Reset diagonal duplicate suppression exactly as an empty DO_CONN does.
replace(quad, "            // XXX don't query this until we know we need it?", """
            const uint8_t *pixel = &threshim->buf[y*ts + x];
            const uint8_t other = 255 - v0;
            if (pixel[1] != other && pixel[ts-1] != other &&
                pixel[ts] != other && pixel[ts+1] != other) {
                connected_last = false;
                continue;
            }""")
replace(quad, "sizeof(struct uint64_zarray_entry *)*(1 + 2 * nclustermap / mem_chunk_size)",
        "sizeof(*mem_pools) * (1 + 4 * (size_t)w * (y1-y0) / mem_chunk_size)")
replace(quad, "tasks[ntasks].nclustermap = nclustermap/(sz / chunksize + 1);",
        "tasks[ntasks].nclustermap = imax(1, nclustermap/(sz / chunksize + 1));")
# Alternate the two halves of one scratch allocation through merge sort.
# At entry both buffers contain the same points. Each child writes to
# its own half, then the original merge (including ties) runs unchanged.
replace(quad, "void ptsort(struct pt *pts, int sz)",
        "void ptsort_work(struct pt *pts, int sz, struct pt *tmp)")
replace(quad, """    struct pt *tmp = malloc(sizeof(struct pt) * sz);

    memcpy(tmp, pts, sizeof(struct pt) * sz);""", "")
replace(quad, """    ptsort(as, asz);
    ptsort(bs, bsz);""", """    ptsort_work(as, asz, pts);
    ptsort_work(bs, bsz, pts + asz);""")
replace(quad, """    free(tmp);

#undef MERGE""", "#undef MERGE")
replace(quad, "        ptsort((struct pt*) cluster->data, zarray_size(cluster));", """
        struct pt *scratch = malloc(sizeof(*scratch) * sz);
        if (!scratch) return 0;
        memcpy(scratch, cluster->data, sizeof(*scratch) * sz);
        ptsort_work((struct pt*) cluster->data, sz, scratch);
        free(scratch);""")
