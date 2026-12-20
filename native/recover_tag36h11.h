/* Included by the checksum-pinned Pupil build, after quick_decode_codeword.
 * Use only the current quad's full-resolution samples. No predicted IDs.
 */
void cv_enable_tag_recovery(apriltag_detector_t *td, int enabled)
{
    td->cv_recovery = enabled;
}

/* Count pre-filter matches. Call only after all decode workers have joined. */
int cv_recovery_matches(apriltag_detector_t *td)
{
    return td->cv_matches;
}

static float cv_recover_tag36h11(apriltag_family_t *family, const double *samples,
                                struct quick_decode_entry *entry)
{
    // The normal decoder uses the border to estimate local black and white.
    // Defocus can mix the thin black border with the white paper around it.
    // Re-estimate the split from both populations of interior cells, retaining
    // the original per-cell correction for illumination gradients.
    double cells[36];
    double split = 0;
    for (int i = 0; i < 36; ++i) {
        int p = 10 * (family->bit_y[i] + 1) + family->bit_x[i] + 1;
        double adjacent = samples[p - 10] + samples[p + 10] + samples[p - 1] + samples[p + 1];
        cells[i] = samples[p] - adjacent / 16;
        split += cells[i];
    }
    split /= 36;
    for (int pass = 0; pass < 4; ++pass) {
        double black = 0, white = 0;
        int count = 0;
        for (int i = 0; i < 36; ++i) {
            if (cells[i] > split) {
                white += cells[i];
                ++count;
            } else {
                black += cells[i];
            }
        }
        if (count < 4 || count > 32)
            return -1;
        const double next = 0.5 * (black / (36 - count) + white / count);
        if (next == split)
            break;
        split = next;
    }
    uint64_t word = 0;
    double black = 0, white = 0;
    int count = 0;
    for (int i = 0; i < 36; ++i) {
        int p = 10 * (family->bit_y[i] + 1) + family->bit_x[i] + 1;
        word <<= 1;
        // Score the original intensities. Sharpening must not inflate confidence.
        if (cells[i] > split) {
            word |= 1;
            ++count;
            white += samples[p] - split;
        } else {
            black += split - samples[p];
        }
    }
    const double margin = fmin(white / (1 + count), black / (37 - count));
    if (!isfinite(margin) || margin < 30)
        return -1;
    struct quick_decode_entry candidate;
    quick_decode_codeword(family, word, &candidate);
    if (candidate.hamming != 0)
        return -1;
    *entry = candidate;
    return (float)margin;
}
