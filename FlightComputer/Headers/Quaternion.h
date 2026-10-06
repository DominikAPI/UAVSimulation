#ifndef QUATERNION_H
#define QUATERNION_H

#include "Vector3.h"
#include "jsfTypes.h"

namespace FlightComputer 
{
    struct Quaternion
    {
        Float32 w;
        Float32 x;
        Float32 y;
        Float32 z;

        Quaternion(Float32 wValue, Float32 xValue, Float32 yValue, Float32 zValue);

        static Quaternion Identity();

        Quaternion operator*(const Quaternion& other) const;
        Vector3 operator*(const Vector3& vector) const;
        Quaternion operator*(Float32 scalar) const;

        Quaternion& operator*=(const Quaternion& other);

        Float32 Magnitude() const;
        Float32 MagnitudeSquared() const;

        Quaternion Conjugate() const;

        bool Normalize(Quaternion& outNormalizedQuaternion) const;
        bool Inverse(Quaternion& outInverseQuaternion) const;
    };

    Quaternion operator*(Float32 scalar, const Quaternion& quaternion);
}

#endif // !QUATERNION_H

