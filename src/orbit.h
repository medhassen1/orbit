#pragma once

// Everything a program needs to build, run, query and draw a simulation.
//
//   #include <orbit/orbit.h>        (installed)   or   #include "orbit.h"   (from src/)
//
// World, Body and Shape are the core; softbody.h builds blobs, ropes and cloth;
// query.h answers ray casts and overlap tests; scene.h reads the text scene format;
// render.h draws SVG and ASCII frames.
#include "aabb.h"
#include "body.h"
#include "collision.h"
#include "filter.h"
#include "joint.h"
#include "query.h"
#include "render.h"
#include "scene.h"
#include "shape.h"
#include "softbody.h"
#include "transform.h"
#include "vec2.h"
#include "version.h"
#include "world.h"
