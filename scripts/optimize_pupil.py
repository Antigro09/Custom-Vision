"""Apply checked edits to the pinned private Pupil source tree only."""
import hashlib
from pathlib import Path
import sys

def replace(file, old, new):
    path = Path(sys.argv[1]) / file
    text = path.read_text()
    if text.count(old) != 1:
        raise ValueError("Unexpected AprilTag source revision")
    path.write_text(text.replace(old, new))

# Replace the upstream thread-count barrier in this exact private build.
# Leave the library's headers, license and platform detection intact.
pool = Path(sys.argv[1]) / "common/workerpool.c"
if hashlib.sha256(pool.read_bytes()).hexdigest() != "2a1262f3f0979858b0a19ef37a63eee394d12cbe645813f918bdd2f95801e850":
    raise ValueError("Unexpected workerpool source revision")
source = pool.read_text()
workers = Path(__file__).resolve().parents[1] / "native/tag_workers.c"
pool.write_text(source[:source.index("struct workerpool {")] + workers.read_text()
                + "\n" + source[source.index("int workerpool_get_nprocs()"):])
# DO_CONN examines exactly these four neighbors. A pixel without an opposing
# neighbor contributes no edge, so it never needs a component lookup.
replace("apriltag_quad_thresh.c", "            // XXX don't query this until we know we need it?", """
            const uint8_t *pixel = &threshim->buf[y*ts + x];
            const uint8_t other = 255 - v0;
            if (pixel[1] != other && pixel[ts - 1] != other &&
                pixel[ts] != other && pixel[ts + 1] != other)
                continue;
""")

quad = "apriltag_quad_thresh.c"
# The 3.1.0 rejection path returns after allocating both maxima arrays.
replace(quad, """    if (nmaxima < 4)
        return 0;""", """    if (nmaxima < 4) {
        free(maxima);
        free(maxima_errs);
        return 0;
    }""")

# Each pixel considers at most four edges. Size the array of *pool pointers*
# for that upper bound. The upstream expression rounds down to a partial
# pointer for small crops. Each worker still allocates payloads on demand.
replace(quad, "sizeof(struct uint64_zarray_entry *)*2*nclustermap/mem_chunk_size",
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

# The seven-tap Gaussian originally used a division for every tap of
# every point. Mirror three values at either end of the cyclic sequence.
# Keep its weights, precision, addition order and thresholds unchanged.
replace(quad, "double *errs = malloc(sizeof(double)*sz);", """
    double *storage = malloc(sizeof(double)*(sz + 6));
    if (!storage) return 0;
    double *errs = storage + 3;""")
replace(quad, "(i + sz - ksz) % sz, (i + ksz) % sz, NULL, &errs[i]",
        "i < ksz ? i + sz - ksz : i - ksz, i + ksz < sz ? i + ksz : i + ksz - sz, NULL, &errs[i]")
replace(quad, "float *f = malloc(sizeof(float)*fsz);", """
        if (fsz != 7) { free(storage); free(y); return 0; }
        float f[7];
        memcpy(storage, errs + sz - 3, 3 * sizeof(double));
        memcpy(errs + sz, errs, 3 * sizeof(double));""")
replace(quad, "errs[(iy + i - fsz / 2 + sz) % sz]", "storage[iy + i]")
replace(quad, "        free(f);", "")
replace(quad, "    free(errs);", "    free(storage);")

# These changes apply to our private library only. No Pupil ABI fields move.
decode = "apriltag.c"
replace("apriltag.h", "    pthread_mutex_t mutex;", """    pthread_mutex_t mutex;
    int cv_recovery;
    int cv_matches;""")
replace(decode, "zarray_t *apriltag_detector_detect(apriltag_detector_t *td, image_u8_t *im_orig)\n{",
        "zarray_t *apriltag_detector_detect(apriltag_detector_t *td, image_u8_t *im_orig)\n{\n    td->cv_matches = 0;")
# The decoder only reads its quad. H is separately allocated on every detection.
replace(decode, "struct quad *quad = quad_copy(quad_original);", "struct quad *quad = quad_original;")
replace(decode, "            quad_destroy(quad);", "")
replace(decode, "    double *values = calloc(family->total_width*family->total_width, sizeof(double));", """
    double local[100] = {0};
    const int len = family->total_width * family->total_width;
    double *values = len <= 100 ? local : calloc(len, sizeof(double));
    if (!values) return -1;
    int complete = 1;""")
replace(decode, "        if (v == -1) {", "        if (v == -1) {\n            complete = 0;")
replace(decode, "    sharpen(td, values, family->total_width);",
        "    if (td->decode_sharpening != 0) sharpen(td, values, family->total_width);")
header = Path(__file__).resolve().parents[1] / "native" / "recover_tag36h11.h"
replace(decode, "float quad_decode(apriltag_detector_t* td,",
        header.read_text() + "\nfloat quad_decode(apriltag_detector_t* td,")
replace(decode, """    quick_decode_codeword(family, rcode, entry);
    free(values);
    return fmin(white_score / white_score_count, black_score / black_score_count);""", """
    quick_decode_codeword(family, rcode, entry);
    float margin = fmin(white_score / white_score_count, black_score / black_score_count);
    if (td->cv_recovery && entry->hamming == 255 && complete &&
        td->decode_sharpening == 0 && family->total_width == 10 &&
        family->width_at_border == 8 && family->nbits == 36 &&
        strcmp(family->name, "tag36h11") == 0 &&
        graymodel_interpolate(&whitemodel, 0, 0) - graymodel_interpolate(&blackmodel, 0, 0) >= 30) {
        margin = cv_recover_tag36h11(family, values, entry);
        if (margin >= 0) {
            pthread_mutex_lock(&td->mutex);
            ++td->cv_matches;
            pthread_mutex_unlock(&td->mutex);
        }
    }
    if (values != local) free(values);
    return margin;""")

# Gradient workers consult shared border pixels after union-find completes.
# Avoid racing to compress shared paths during this read-only phase.
replace(quad, "zarray_t* do_gradient_clusters(", """
static inline uint32_t cv_root(const unionfind_t *uf, uint32_t index)
{
    while (uf->data[index].parent != index)
        index = uf->data[index].parent;
    return index;
}

zarray_t* do_gradient_clusters(""")
for key in ("rep0", "rep1"):
    replace(quad, key + " = unionfind_get_representative(uf,", key + " = cv_root(uf,")
    replace(quad, "unionfind_get_set_size(uf, " + key + ")", "uf->data[" + key + "].size")
