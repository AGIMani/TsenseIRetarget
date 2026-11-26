/* Standalone regression run for the Linux x86_64 (little-endian binary64) SDK. */
#include "tsensei_retarget.h"
#include <stdio.h>
#include <stdint.h>
#include <string.h>

static int check_sequence(FILE *in, const char *yaml_left, const char *yaml_right,
                          int pinch_enabled, uint32_t seq, size_t *angles, size_t *mismatches) {
    uint32_t side, frame, count;
    if (fread(&side, 4, 1, in) != 1 || fread(&frame, 4, 1, in) != 1 ||
        fread(&count, 4, 1, in) != 1 || side > 1 || frame > 1 || count == 0)
        return 0;
    const char *path = side ? yaml_right : yaml_left;
    tsr_handle *handles[2] = {NULL, NULL};
    int ok = 0;
    for (int m = 0; m < 2; ++m) {
        if (tsr_create((int)side, path, &handles[m]) != TSR_OK) {
            fprintf(stderr, "%s\n", tsr_last_error());
            goto done;
        }
        if (!pinch_enabled && tsr_set_pinch_enabled(handles[m], 0) != TSR_OK) {
            fprintf(stderr, "%s\n", tsr_last_error());
            goto done;
        }
    }
    for (uint32_t f = 0; f < count; ++f) {
        double xyz[TSR_XYZ_COUNT], expected[2][TSR_JOINT_COUNT];
        if (fread(xyz, sizeof(double), TSR_XYZ_COUNT, in) != TSR_XYZ_COUNT ||
            fread(expected, sizeof(double), 2 * TSR_JOINT_COUNT, in) != 2 * TSR_JOINT_COUNT) goto done;
        if (tsr_reset(handles[1]) != TSR_OK) goto done;
        for (int m = 0; m < 2; ++m) {
            double out[TSR_JOINT_COUNT];
            if (tsr_solve(handles[m], (int)frame, xyz, TSR_XYZ_COUNT, out, TSR_JOINT_COUNT) != TSR_OK) {
                fprintf(stderr, "%s\n", tsr_last_error());
                goto done;
            }
            for (size_t j = 0; j < TSR_JOINT_COUNT; ++j) {
                if (memcmp(&out[j], &expected[m][j], sizeof(double)) != 0) {
                    if (*mismatches == 0)
                        fprintf(stderr, "First difference: sequence %u, frame %u (0-based), %s, %s, expected %a, got %a\n",
                                seq, f, m ? "cold" : "continuous", tsr_joint_name(handles[m], j),
                                expected[m][j], out[j]);
                    ++*mismatches;
                }
                ++*angles;
            }
        }
    }
    ok = 1;
done:
    for (int m = 0; m < 2; ++m) tsr_destroy(handles[m]);
    return ok;
}
int main(int argc, char **argv) {
    if (argc != 4 && (argc != 5 || (strcmp(argv[4], "on") && strcmp(argv[4], "off")))) {
        fprintf(stderr, "Usage: %s reference.bin left.yaml right.yaml [on|off]\n", argv[0]);
        return 2;
    }
    const int pinch_enabled = argc == 4 || !strcmp(argv[4], "on");
    FILE *in = fopen(argv[1], "rb");
    if (!in) { perror(argv[1]); return 2; }
    char magic[8];
    uint32_t n = 0;
    size_t angles = 0, mismatches = 0;
    int ok = fread(magic, 1, 8, in) == 8 && !memcmp(magic, "TSRGOLD1", 8) &&
             fread(&n, 4, 1, in) == 1 && n > 0;
    for (uint32_t seq = 0; ok && seq < n; ++seq)
        ok = check_sequence(in, argv[2], argv[3], pinch_enabled, seq, &angles, &mismatches);
    ok = ok && fgetc(in) == EOF && !ferror(in);
    fclose(in);
    if (!ok) { fputs("Invalid fixture or solve failed\n", stderr); return 2; }
    printf("%zu joint values checked; %zu bitwise differences\n", angles, mismatches);
    return mismatches != 0;
}
