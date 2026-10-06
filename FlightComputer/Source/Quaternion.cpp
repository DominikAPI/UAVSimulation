#include "Quaternion.h"
#include <cmath>

namespace FlightComputer {
	Quaternion::Quaternion(Float32 wValue, Float32 xValue, Float32 yValue, Float32 zValue)
		: w(wValue), x(xValue), y(yValue), z(zValue) { }

	Quaternion Quaternion::Identity()
	{
		return Quaternion(1.0F, 0.0F, 0.0F, 0.0F);
	}

	Quaternion Quaternion::operator*(const Quaternion& other) const
	{
		return Quaternion(
			(w * other.w) - (x * other.x) - (y * other.y) - (z * other.z),
			(w * other.x) + (x * other.w) + (y * other.z) - (z * other.y),
			(w * other.y) - (x * other.z) + (y * other.w) + (z * other.x),
			(w * other.z) + (x * other.y) - (y * other.x) + (z * other.w));
	}

	Quaternion& Quaternion::operator*=(const Quaternion& other)
	{
		*this = *this * other;
		return *this;
	}

	Vector3 Quaternion::operator*(const Vector3& vector) const
	{
		const Vector3 qv(x, y, z);
		const Vector3 uv = Cross(qv, vector);
		const Vector3 uuv = Cross(qv, uv);

		return vector + ((uv * w) + uuv) * 2.0F;
	}

	Float32 Quaternion::MagnitudeSquared() const
	{
		return (w * w) + (x * x) + (y * y) + (z * z);
	}

	Float32 Quaternion::Magnitude() const
	{
		return std::sqrt(MagnitudeSquared());
	}

	Quaternion Quaternion::Conjugate() const
	{
		return Quaternion(w, -x, -y, -z);
	}

	bool Quaternion::Inverse(Quaternion& outInverseQuaternion) const
	{
		const Float32 magnitudeSquared = MagnitudeSquared();
		constexpr Float32 kEpsilon = 1e-6F;

		if (magnitudeSquared <= kEpsilon)
		{
			outInverseQuaternion = Identity();
			return false;
		}

		const Float32 inverseMagnitudeSquared = 1.0F / magnitudeSquared;
		outInverseQuaternion = Conjugate() * inverseMagnitudeSquared;

		return true;
	}

	bool Quaternion::Normalize(Quaternion& outNormalizedQuaternion) const
	{
		const Float32 magnitude = Magnitude();
		constexpr Float32 kEpsilon = 1e-6F;

		if (magnitude <= kEpsilon)
		{
			outNormalizedQuaternion = Identity();
			return false;
		}

		const Float32 inverseMagnitude = 1.0F / magnitude;

		outNormalizedQuaternion = Quaternion(
			w * inverseMagnitude,
			x * inverseMagnitude,
			y * inverseMagnitude,
			z * inverseMagnitude);

		return true;
	}

	Quaternion Quaternion::operator*(Float32 scalar) const
	{
		return Quaternion(
			w * scalar,
			x * scalar,
			y * scalar,
			z * scalar);
	}

	Quaternion operator*(Float32 scalar, const Quaternion& quaternion)
	{
		return quaternion * scalar;
	}
}