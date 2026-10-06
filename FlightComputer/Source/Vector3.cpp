#include "Vector3.h"
#include <cmath>

namespace FlightComputer 
{
	Vector3::Vector3(Float32 xValue, Float32 yValue, Float32 zValue) : x(xValue), y(yValue), z(zValue) {}

	Vector3 Vector3::operator+(const Vector3& other) const
	{
		return Vector3(x + other.x, y + other.y, z + other.z);
	}

	Vector3 Vector3::operator-(const Vector3& other) const
	{
		return Vector3(x - other.x, y - other.y, z - other.z);
	}

	Vector3 Vector3::operator*(Float32 scalar) const
	{
		return Vector3(x * scalar, y * scalar, z * scalar);
	}

	Vector3 Vector3::operator/(Float32 scalar) const
	{
		return Vector3(x / scalar, y / scalar, z / scalar);
	}

	Vector3& Vector3::operator+=(const Vector3& other)
	{
		x += other.x;
		y += other.y;
		z += other.z;

		return *this;
	}

	Vector3& Vector3::operator-=(const Vector3& other)
	{
		x -= other.x;
		y -= other.y;
		z -= other.z;

		return *this;
	}

	Float32 Vector3::Magnitude() const
	{
		return std::sqrt(MagnitudeSquared());
	}

	Float32 Vector3::MagnitudeSquared() const
	{
		return (x * x) + (y * y) + (z * z);
	}


	Float32 Dot(const Vector3& left, const Vector3& right)
	{
		return left.x * right.x + left.y * right.y + left.z * right.z;
	}

	Vector3 Cross(const Vector3& left, const Vector3& right)
	{
		return Vector3(left.y * right.z - left.z * right.y, left.z * right.x - left.x * right.z, left.x * right.y - left.y * right.x);
	}

	bool Normalize(const Vector3& inputVector, Vector3& outNormalizedVector)
	{
		const Float32 magnitude = inputVector.Magnitude();
		constexpr Float32 kEpsilon = 1e-6f;

		if (magnitude <= kEpsilon)
		{
			outNormalizedVector = Vector3(0.0f, 0.0f, 0.0f);
			return false;
		}
			
		const Float32 invMagnitude = 1.0f / magnitude;
		outNormalizedVector = inputVector * invMagnitude;
		return true;
	}

}