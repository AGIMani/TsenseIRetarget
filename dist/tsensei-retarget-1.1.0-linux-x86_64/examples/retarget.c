#include "tsensei_retarget.h"
#include <ctype.h>
#include <stdio.h>
#include <string.h>

int main(int argc, char **argv) {
    if (argc != 5 && argc != 6) {
        fprintf(stderr, "Usage: %s left|right calibration.yaml wrist|world points.xyz [default|off]\n", argv[0]);
        return 2;
    }
    int side, frame;
    if (strcmp(argv[1], "left") == 0) side = TSR_LEFT;
    else if (strcmp(argv[1], "right") == 0) side = TSR_RIGHT;
    else { fputs("Expected left or right\n", stderr); return 2; }
    if (strcmp(argv[3], "wrist") == 0) frame = TSR_WRIST;
    else if (strcmp(argv[3], "world") == 0) frame = TSR_MEDIAPIPE_WORLD;
    else { fputs("Expected wrist or world\n", stderr); return 2; }
    int disable_pinch = 0;
    if (argc == 6) {
        if (strcmp(argv[5], "off") == 0) disable_pinch = 1;
        else if (strcmp(argv[5], "default") != 0) {
            fputs("Expected default or off for pinch attraction\n", stderr);
            return 2;
        }
    }

    FILE *in = fopen(argv[4], "r");
    if (!in) { perror(argv[4]); return 2; }
    double xyz[TSR_XYZ_COUNT], angles[TSR_JOINT_COUNT];
    for (int i = 0; i < TSR_XYZ_COUNT; ++i) {
        if (fscanf(in, "%lf", &xyz[i]) != 1) {
            fputs("Expected 21 lines of x y z in metres\n", stderr);
            fclose(in); return 2;
        }
    }
    int ch;
    while ((ch = fgetc(in)) != EOF && isspace((unsigned char)ch)) {}
    fclose(in);
    if (ch != EOF) { fputs("Unexpected trailing data in points file\n", stderr); return 2; }

    tsr_handle *hand = NULL;
    int status = tsr_create(side, argv[2], &hand);
    if (status == TSR_OK && disable_pinch)
        status = tsr_set_pinch_enabled(hand, 0);
    if (status == TSR_OK)
        status = tsr_solve(hand, frame, xyz, TSR_XYZ_COUNT, angles, TSR_JOINT_COUNT);
    if (status == TSR_OK) {
        puts("joint_name,angle_rad");
        for (int i = 0; i < TSR_JOINT_COUNT; ++i)
            printf("%s,%.12g\n", tsr_joint_name(hand, i), angles[i]);
    } else {
        fprintf(stderr, "Retarget error %d: %s\n", status, tsr_last_error());
    }
    tsr_destroy(hand);
    return status == TSR_OK ? 0 : 1;
}
