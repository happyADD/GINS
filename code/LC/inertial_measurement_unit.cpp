#include "inertial_measurement_unit.h"
#include <iostream>
using namespace std;

Inertial_Measurement_Unit::Inertial_Measurement_Unit()
{
    accelMarkov = Vector3d::Zero();
    gyrosBias   = Vector3d::Zero();
    gyrosOffset = Vector3d::Zero();
    gyrosMarkov  = Vector3d::Zero();
    Fibb = Vector3d::Zero();
    Wibb = Vector3d::Zero();
    Magb = Vector3d::Zero();
    bar = 0;
    tor = 0;
}

void Inertial_Measurement_Unit::Correction()
{
    Fibb = Fibb - accelMarkov;
    Wibb = Wibb - gyrosBias - gyrosMarkov - gyrosOffset;
}
