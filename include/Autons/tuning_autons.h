#pragma once
#include "../Controls/Drive.h"

class Drive;

extern Drive chassis;

extern void default_constants();
extern void motion_chain_constants();
extern void odom_constants();

void cascade_test();
void toggle_test();
void turn_test();
void drive_test();
void odom_test_point();
