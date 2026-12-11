#include "FlightComputer.h"

#include <cmath>

namespace FlightComputer
{
    namespace
    {
        const Float32 kStandardGravity = 9.80665F;
        const Float32 kOneG = 1.0F;
        const Float32 kSurfaceMin = -1.0F;
        const Float32 kSurfaceMax = 1.0F;
        const Float32 kLeverMin = 0.0F;
        const Float32 kLeverMax = 1.0F;
        const Float32 kMinAlphaForScaling = 0.05F; // rad, below this the alpha ratio is too noisy
        const Float32 kMaxDeltaTime = 0.1F;        // s, longer steps (hitches) are clamped
        const Float32 kRollAuthorityMargin = 0.9F;
    }

    FlightComputerConfig FlightComputer::MakeDefaultConfig()
    {
        FlightComputerConfig defaults = FlightComputerConfig();

        defaults.maxLoadFactor = 7.5F;
        defaults.minLoadFactor = -3.0F;
        defaults.maxRollRate = 3.14F;            // ~180 deg/s
        defaults.usableLiftCoefficient = 1.1F;   // ~80 % of CLmax (1.38)

        defaults.massKg = 200.0F;
        defaults.wingAreaM2 = 2.1F;

        defaults.referenceDynamicPressure = 2205.0F;   // 60 m/s at sea level
        defaults.minScheduleDynamicPressure = 500.0F;
        defaults.pitchFeedforwardPerG = 0.18F;
        defaults.pitchKp = 0.09F;
        defaults.pitchKi = 0.6F;
        defaults.pitchKq = 0.3F;
        defaults.pitchIntegratorLimit = 0.4F;

        defaults.maxAngleOfAttack = 0.19F;       // ~11 deg (stall at 14 deg)
        defaults.minAngleOfAttack = -0.24F;      // ~-14 deg (negative stall at ~-18.7 deg)
        defaults.zeroLiftAngleOfAttack = -0.041F;

        defaults.loadFactorRateLimit = 6.0F;
        defaults.loadFactorLeadTime = 0.15F;
        defaults.angleOfAttackLeadTime = 0.2F;
        defaults.rateFilterTimeConstant = 0.05F;

        defaults.referenceAirspeed = 60.0F;
        defaults.minScheduleAirspeed = 20.0F;
        defaults.rollRateEffectiveness = 0.05F;
        defaults.rollKp = 0.3F;
        defaults.rollKi = 1.0F;
        defaults.rollIntegratorLimit = 0.4F;

        defaults.aileronRudderInterconnect = 0.2F;
        defaults.sideslipToRudderGain = 2.0F;
        defaults.yawDamperGain = 0.6F;
        defaults.yawDamperWashoutTime = 1.0F;
        defaults.maxSideslipCommand = 0.105F;    // ~6 deg
        defaults.rudderPerSideslip = 3.3F;

        return defaults;
    }

    FlightComputerStatus FlightComputer::MakeInitialStatus()
    {
        FlightComputerStatus initialStatus = FlightComputerStatus();
        initialStatus.loadFactor = kOneG;
        initialStatus.commandedLoadFactor = kOneG;
        initialStatus.commandedRollRate = 0.0F;
        initialStatus.loadFactorLimitActive = false;
        initialStatus.inputValid = true;
        return initialStatus;
    }

    // Member initializers follow the declaration order (AV Rule 75).
    FlightComputer::FlightComputer()
        : config(MakeDefaultConfig()),
        status(MakeInitialStatus()),
        pitchIntegrator(0.0F),
        initialized(false),
        rateLimitedLoadFactor(kOneG),
        previousLoadFactor(kOneG),
        loadFactorRate(0.0F),
        previousAngleOfAttack(0.0F),
        angleOfAttackRate(0.0F),
        hasPreviousSample(false),
        yawRateLowPass(0.0F),
        rollIntegrator(0.0F),
        lastOutput()
    {}

    void FlightComputer::Initialize(const FlightComputerConfig& newConfig)
    {
        config = newConfig;
        ResetState();
        initialized = IsConfigValid(config);
    }

    void FlightComputer::ResetState()
    {
        status = MakeInitialStatus();
        pitchIntegrator = 0.0F;
        rateLimitedLoadFactor = kOneG;
        previousLoadFactor = kOneG;
        loadFactorRate = 0.0F;
        previousAngleOfAttack = 0.0F;
        angleOfAttackRate = 0.0F;
        hasPreviousSample = false;
        yawRateLowPass = 0.0F;
        rollIntegrator = 0.0F;
        lastOutput = ControlOutput();
    }

    const FlightComputerStatus& FlightComputer::GetStatus() const
    {
        return status;
    }

    ControlOutput FlightComputer::Update(const FlightComputerInput& input, const FlightCommand& command, Float32 deltaTime)
    {
        ControlOutput output = ControlOutput();

        if (initialized && (deltaTime > 0.0F))
        {
            status.inputValid = IsInputValid(input, command);

            if (status.inputValid)
            {
                const Float32 stepTime = Min(deltaTime, kMaxDeltaTime);
                output.elevator = UpdatePitchAxis(input, command, stepTime);
                output.aileron = UpdateRollAxis(input, command, stepTime);
                output.rudder = UpdateYawAxis(input, command, output.aileron, stepTime);
                output.throttle = Clamp(command.throttle, kLeverMin, kLeverMax);
                output.speedbrake = Clamp(command.speedbrake, kLeverMin, kLeverMax);
                lastOutput = output;
            }
            else
            {
                // Invalid sensor or command data: hold the last valid output.
                output = lastOutput;
            }
        }

        return output;
    }

    bool FlightComputer::IsConfigValid(const FlightComputerConfig& candidate)
    {
        // Every value used as a divisor or as an ordered limit must be checked here.
        const bool airframeValid = (candidate.massKg > 0.0F) && (candidate.wingAreaM2 > 0.0F);
        const bool envelopeValid = (candidate.maxLoadFactor > kOneG)
            && (candidate.minLoadFactor < 0.0F)
            && (candidate.usableLiftCoefficient > 0.0F)
            && (candidate.maxAngleOfAttack > candidate.zeroLiftAngleOfAttack)
            && (candidate.minAngleOfAttack < candidate.zeroLiftAngleOfAttack);
        const bool schedulingValid = (candidate.referenceDynamicPressure > 0.0F)
            && (candidate.minScheduleDynamicPressure > 0.0F)
            && (candidate.referenceAirspeed > 0.0F)
            && (candidate.minScheduleAirspeed > 0.0F)
            && (candidate.rollRateEffectiveness > 0.0F);
        const bool filtersValid = (candidate.rateFilterTimeConstant > 0.0F)
            && (candidate.yawDamperWashoutTime > 0.0F)
            && (candidate.loadFactorRateLimit > 0.0F);

        return airframeValid && envelopeValid && schedulingValid && filtersValid;
    }

    bool FlightComputer::IsFinite(Float32 value)
    {
        return std::isfinite(value);
    }

    bool FlightComputer::IsInputValid(const FlightComputerInput& input, const FlightCommand& command)
    {
        const bool sensorsValid = IsFinite(input.specificForce.z)
            && IsFinite(input.angularVelocity.x)
            && IsFinite(input.angularVelocity.y)
            && IsFinite(input.angularVelocity.z)
            && IsFinite(input.airspeed)
            && IsFinite(input.angleOfAttack)
            && IsFinite(input.sideslip)
            && IsFinite(input.dynamicPressure);
        const bool commandValid = IsFinite(command.pitchCommand)
            && IsFinite(command.rollCommand)
            && IsFinite(command.yawCommand)
            && IsFinite(command.throttle)
            && IsFinite(command.speedbrake);

        return sensorsValid && commandValid;
    }
    Float32 FlightComputer::UpdatePitchAxis(const FlightComputerInput& input, const FlightCommand& command, Float32 deltaTime)
    {
        // 1. Stick shaping: neutral stick = 1 g.
        const Float32 stick = Clamp(command.pitchCommand, kSurfaceMin, kSurfaceMax);
        Float32 demandedLoadFactor = kOneG;
        if (stick >= 0.0F)
        {
            demandedLoadFactor = kOneG + (stick * (config.maxLoadFactor - kOneG));
        }
        else
        {
            demandedLoadFactor = kOneG + (stick * (kOneG - config.minLoadFactor));
        }

        // 2. Measured load factor (FRD z points down) and filtered rates.
        const Float32 loadFactor = -input.specificForce.z / kStandardGravity;
        if (hasPreviousSample && (config.rateFilterTimeConstant > 0.0F))
        {
            const Float32 filterGain = 1.0F - std::exp(-deltaTime / config.rateFilterTimeConstant);
            const Float32 rawLoadFactorRate = (loadFactor - previousLoadFactor) / deltaTime;
            const Float32 rawAngleOfAttackRate = (input.angleOfAttack - previousAngleOfAttack) / deltaTime;
            loadFactorRate += (rawLoadFactorRate - loadFactorRate) * filterGain;
            angleOfAttackRate += (rawAngleOfAttackRate - angleOfAttackRate) * filterGain;
        }
        previousLoadFactor = loadFactor;
        previousAngleOfAttack = input.angleOfAttack;
        hasPreviousSample = true;

        // Short-horizon prediction: act before the limit is crossed, not after.
        const Float32 predictedLoadFactor = loadFactor + (config.loadFactorLeadTime * loadFactorRate);
        const Float32 predictedAngleOfAttack = input.angleOfAttack + (config.angleOfAttackLeadTime * angleOfAttackRate);

        // 3. Envelope: structural limit and lift available at the usable CL.
        const Float32 dynamicPressure = Max(input.dynamicPressure, 0.0F);
        const Float32 weight = config.massKg * kStandardGravity;
        const Float32 availableLoadFactor =
            (dynamicPressure * config.wingAreaM2 * config.usableLiftCoefficient) / weight;

        Float32 upperLimit = Min(config.maxLoadFactor, availableLoadFactor);
        Float32 lowerLimit = Max(config.minLoadFactor, -availableLoadFactor);

        // 4. Angle-of-attack protection, on the predicted values.
        const Float32 alphaFromZeroLift = predictedAngleOfAttack - config.zeroLiftAngleOfAttack;
        if ((alphaFromZeroLift > kMinAlphaForScaling) && (predictedLoadFactor > 0.0F))
        {
            const Float32 alphaLimitedLoadFactor = predictedLoadFactor *
                ((config.maxAngleOfAttack - config.zeroLiftAngleOfAttack) / alphaFromZeroLift);
            upperLimit = Min(upperLimit, alphaLimitedLoadFactor);
        }
        if ((alphaFromZeroLift < -kMinAlphaForScaling) && (predictedLoadFactor < 0.0F))
        {
            const Float32 alphaLimitedLoadFactor = predictedLoadFactor *
                ((config.minAngleOfAttack - config.zeroLiftAngleOfAttack) / alphaFromZeroLift);
            lowerLimit = Max(lowerLimit, alphaLimitedLoadFactor);
        }
        if (lowerLimit > upperLimit)
        {
            lowerLimit = upperLimit;
        }

        // 5. Stick prefilter (g onset rate). The envelope limits always apply immediately.
        const Float32 envelopeLoadFactor = Clamp(demandedLoadFactor, lowerLimit, upperLimit);
        const Float32 maxStep = config.loadFactorRateLimit * deltaTime;
        rateLimitedLoadFactor = Clamp(envelopeLoadFactor,
            rateLimitedLoadFactor - maxStep,
            rateLimitedLoadFactor + maxStep);
        rateLimitedLoadFactor = Clamp(rateLimitedLoadFactor, lowerLimit, upperLimit);

        const Float32 commandedLoadFactor = rateLimitedLoadFactor;
        const Float32 error = commandedLoadFactor - predictedLoadFactor;

        // 6. Gain scheduling with dynamic pressure.
        const Float32 scheduledPressure = Max(dynamicPressure, config.minScheduleDynamicPressure);
        const Float32 gainScale = config.referenceDynamicPressure / scheduledPressure;

        const Float32 feedforward = config.pitchFeedforwardPerG * (commandedLoadFactor - kOneG) * gainScale;
        const Float32 proportional = config.pitchKp * error * gainScale;
        const Float32 damping = -config.pitchKq * input.angularVelocity.y * gainScale;

        // 7. Integrator: never push further into the alpha limit, but always allow unwinding.
        const Float32 unsaturated = feedforward + proportional + damping + pitchIntegrator;
        const bool saturatedHigh = (unsaturated >= kSurfaceMax) && (error > 0.0F);
        const bool saturatedLow = (unsaturated <= kSurfaceMin) && (error < 0.0F);
        const bool alphaHigh = (input.angleOfAttack >= config.maxAngleOfAttack) && (error > 0.0F);
        const bool alphaLow = (input.angleOfAttack <= config.minAngleOfAttack) && (error < 0.0F);
        if ((!saturatedHigh) && (!saturatedLow) && (!alphaHigh) && (!alphaLow))
        {
            pitchIntegrator += config.pitchKi * error * gainScale * deltaTime;
            pitchIntegrator = Clamp(pitchIntegrator, -config.pitchIntegratorLimit, config.pitchIntegratorLimit);
        }

        const Float32 elevator =
            Clamp(feedforward + proportional + damping + pitchIntegrator, kSurfaceMin, kSurfaceMax);

        status.loadFactor = loadFactor;
        status.commandedLoadFactor = commandedLoadFactor;
        status.loadFactorLimitActive = (demandedLoadFactor > upperLimit) || (demandedLoadFactor < lowerLimit);

        return elevator;
    }

    Float32 FlightComputer::UpdateRollAxis(const FlightComputerInput& input, const FlightCommand& command, Float32 deltaTime)
    {
        const Float32 speed = Max(input.airspeed, config.minScheduleAirspeed);
        const Float32 speedScale = config.referenceAirspeed / speed;

        // Never command more roll rate than full aileron can deliver at this airspeed.
        const Float32 achievableRollRate = config.rollRateEffectiveness * speed * kRollAuthorityMargin;
        const Float32 rollRateLimit = Min(config.maxRollRate, achievableRollRate);
        const Float32 commandedRollRate = Clamp(command.rollCommand, kSurfaceMin, kSurfaceMax) * rollRateLimit;

        const Float32 rateError = commandedRollRate - input.angularVelocity.x;

        const Float32 feedforward = commandedRollRate / (config.rollRateEffectiveness * speed);
        const Float32 proportional = config.rollKp * rateError * speedScale;

        // Integrator (bank-angle hold at neutral stick), with anti-windup.
        const Float32 unsaturated = feedforward + proportional + rollIntegrator;
        const bool saturatedHigh = (unsaturated >= kSurfaceMax) && (rateError > 0.0F);
        const bool saturatedLow = (unsaturated <= kSurfaceMin) && (rateError < 0.0F);
        if ((!saturatedHigh) && (!saturatedLow))
        {
            rollIntegrator += config.rollKi * rateError * speedScale * deltaTime;
            rollIntegrator = Clamp(rollIntegrator, -config.rollIntegratorLimit, config.rollIntegratorLimit);
        }

        status.commandedRollRate = commandedRollRate;

        return Clamp(feedforward + proportional + rollIntegrator, kSurfaceMin, kSurfaceMax);
    }

    Float32 FlightComputer::UpdateYawAxis(const FlightComputerInput& input, const FlightCommand& command,
        Float32 aileron, Float32 deltaTime)
    {
        // Pedal commands sideslip. Nose right (+) means air from the left: negative sideslip.
        const Float32 pedal = Clamp(command.yawCommand, kSurfaceMin, kSurfaceMax);
        const Float32 commandedSideslip = -pedal * config.maxSideslipCommand;
        const Float32 sideslipError = input.sideslip - commandedSideslip;

        // Washout: a steady turn rate passes through, yaw oscillations are damped.
        if (config.yawDamperWashoutTime > 0.0F)
        {
            const Float32 washoutGain = 1.0F - std::exp(-deltaTime / config.yawDamperWashoutTime);
            yawRateLowPass += (input.angularVelocity.z - yawRateLowPass) * washoutGain;
        }
        const Float32 yawRateWashedOut = input.angularVelocity.z - yawRateLowPass;

        const Float32 speed = Max(input.airspeed, config.minScheduleAirspeed);
        const Float32 speedScale = config.referenceAirspeed / speed;

        const Float32 feedforward = -config.rudderPerSideslip * commandedSideslip;
        const Float32 coordination = (config.aileronRudderInterconnect * aileron)
            + (config.sideslipToRudderGain * sideslipError);
        const Float32 damper = -config.yawDamperGain * yawRateWashedOut * speedScale;

        return Clamp(feedforward + coordination + damper, kSurfaceMin, kSurfaceMax);
    }

    Float32 FlightComputer::Clamp(Float32 value, Float32 low, Float32 high)
    {
        Float32 result = value;
        if (result < low)
        {
            result = low;
        }
        if (result > high)
        {
            result = high;
        }
        return result;
    }

    Float32 FlightComputer::Min(Float32 left, Float32 right)
    {
        Float32 result = left;
        if (right < left)
        {
            result = right;
        }
        return result;
    }

    Float32 FlightComputer::Max(Float32 left, Float32 right)
    {
        Float32 result = left;
        if (right > left)
        {
            result = right;
        }
        return result;
    }
}