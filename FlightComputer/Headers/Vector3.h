#ifndef VECTOR3_H
#define VECTOR3_H

#include "jsfTypes.h"

namespace FlightComputer {

    struct Vector3
    {
        Float32 x;
        Float32 y;
        Float32 z;

        Vector3(Float32 xValue, Float32 yValue, Float32 zValue);

        Vector3 operator+(const Vector3& other) const;
        Vector3 operator-(const Vector3& other) const;

        Vector3 operator*(Float32 scalar) const;
        Vector3 operator/(Float32 scalar) const;

        Vector3& operator+=(const Vector3& other);
        Vector3& operator-=(const Vector3& other);

        Float32 Magnitude() const;
        Float32 MagnitudeSquared() const;
    };

    Float32 Dot(const Vector3& left, const Vector3& right);
    Vector3 Cross(const Vector3& left, const Vector3& right);
    bool Normalize(const Vector3& inputVector, Vector3& outNormalizedVector);

    inline Vector3 operator*(Float32 scalar, const Vector3& v) { return v * scalar; }
}

#endif // VECTOR3_H

