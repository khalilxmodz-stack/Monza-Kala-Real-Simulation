#include "physics/track.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
static int failures;
static void check(const char*n,int ok){printf("%s: %s\n",ok?"PASS":"FAIL",n);if(!ok)failures++;}
int main(void){
    MonzaTrack t;monza_track_build(&t);
    float road=monza_track_height_at(66,0,&t),inside=monza_track_height_at(0,0,&t);
    float grass=monza_track_height_at(80,0,&t),outside=monza_track_height_at(180,0,&t);
    check("96 road segments form a closed indexed mesh",t.road_indices[MONZA_TRACK_SEGMENTS*6-1]<MONZA_TRACK_SEGMENTS*2);
    check("triangle ray hits road surface",isfinite(road)&&road>-.05f&&road<.15f);
    check("triangle ray hits infield ground",fabsf(inside+.35f)<.001f);
    check("triangle ray hits grass outside asphalt",fabsf(grass+.35f)<.001f);
    check("outside collision mesh returns no invented floor",outside<-1);
    printf("track checks: %d passed, %d failed\n",5-failures,failures);
    return failures?EXIT_FAILURE:EXIT_SUCCESS;
}
