#include "RJP.h"
#include <limits.h>
#include <string.h>

namespace Jurvo
{

    const uint8_t RJP::VersionMajor;
    const uint8_t RJP::VersionMinor;
    const uint8_t RJP::VersionPatch;
    const uint32_t RJP::DefaultBaudRate;
    const RJP::Angle RJP::AngleScale;
    const RJP::Angle RJP::DefaultPip;
    const uint8_t RJP::MaxServos;
    const uint8_t RJP::MaxFunctions;
    const uint8_t RJP::MaxMacros;
    const uint8_t RJP::MaxNameLength;
    const uint8_t RJP::MaxQueuedCommands;

    RJP::RJP()
        : stream_(nullptr),
          servoCount_(0),
          functionCount_(0),
          macroCount_(0),
          queueHead_(0),
          queueTail_(0),
          queueCount_(0),
          defaultPip_(JURVO_RJP_DEFAULT_PIP_CENTIDEGREES),
          lastError_(0),
          parserLastByteAt_(0),
          parserState_(StateIdle),
          parsedTargetKind_(TargetAbsolute),
          parsedAngle_(0),
          parsedRelativeAngleSpecified_(false),
          parsedAllServos_(false),
          parsedServoIndex_(0),
          parsedRelativeNegative_(false),
          parsedRelativeKind_(RelativeDegrees),
          parsedRelativeAmount_(0),
          parsedPipMagnitude_(0),
          parsedPipDigits_(0),
          nameLength_(0),
          tokenLength_(0),
          functionMagnitude_(0),
          functionDigits_(0),
          functionNegative_(false),
          functionSignSeen_(false),
          parsedFunctionValue_(0),
          queryTargetKind_(0),
          queryAttribute_(0),
          activeCommandValid_(false)
    {
        for (uint8_t i = 0; i < JURVO_RJP_MAX_SERVOS; ++i)
        {
            servos_[i].name[0] = '\0';
            servos_[i].minimum = 0;
            servos_[i].between = 0;
            servos_[i].maximum = 0;
            servos_[i].current = 0;
            servos_[i].pip = defaultPip_;
            servos_[i].pin = 0;
            servos_[i].minimumPulseUs = 0;
            servos_[i].maximumPulseUs = 0;
            servos_[i].attached = false;
        }

        for (uint8_t i = 0; i < JURVO_RJP_MAX_FUNCTIONS; ++i)
        {
            functions_[i].name[0] = '\0';
            functions_[i].defaultValue = 0;
            functions_[i].callback = nullptr;
            functions_[i].context = nullptr;
        }

        for (uint8_t i = 0; i < JURVO_RJP_MAX_MACROS; ++i)
        {
            macros_[i].name[0] = '\0';
            macros_[i].amount = 0;
            macros_[i].inPip = false;
        }

        resetParser();
    }

    void RJP::setup(uint32_t baudRate)
    {
        if (baudRate == 0)
        {
            reportConfigurationError(ErrorInvalidConfiguration);
            return;
        }
        Serial.begin(baudRate);
        begin(static_cast<Stream &>(Serial));
    }

    void RJP::begin(Stream &serialPort)
    {
        stream_ = &serialPort;
        resetParser();
        lastError_ = 0;
    }

    void RJP::runtime()
    {
        const uint32_t now = millis();
#if JURVO_RJP_COMMAND_TIMEOUT_MS > 0
        if (parserState_ != StateIdle && static_cast<uint32_t>(now - parserLastByteAt_) > JURVO_RJP_COMMAND_TIMEOUT_MS)
        {
            if (parserState_ != StateDiscard)
            {
                emitError(ErrorCommandTimeout);
            }
            resetParser();
        }
#endif
        serviceQueue();

        if (stream_ != nullptr)
        {
            uint8_t processed = 0;
            while (stream_->available() > 0 && processed < JURVO_RJP_MAX_INPUT_PER_RUNTIME)
            {
                const int incoming = stream_->read();
                if (incoming < 0)
                {
                    break;
                }
                consume(static_cast<char>(incoming));
                ++processed;
            }
        }

        serviceQueue();
    }

    bool RJP::newServo(const char *name, uint8_t pin, Angle minimum, Angle between, Angle maximum, uint16_t minimumPulseUs, uint16_t maximumPulseUs)
    {
        return newServo(name, pin, minimum, between, maximum, minimumPulseUs, maximumPulseUs, defaultPip_);
    }

    bool RJP::newServo(const char *name, uint8_t pin, Angle minimum, Angle between, Angle maximum, uint16_t minimumPulseUs, uint16_t maximumPulseUs, Angle pip)
    {
        char validatedName[JURVO_RJP_MAX_NAME_LENGTH + 1];

        if (!validateIdentifier(name, validatedName, false))
        {
            if (name != nullptr && strlen(name) > JURVO_RJP_MAX_NAME_LENGTH)
            {
                reportConfigurationError(ErrorNameTooLong);
            }
            else
            {
                reportConfigurationError(ErrorInvalidIdentifier);
            }
            return false;
        }

        if (findServo(validatedName) >= 0)
        {
            reportConfigurationError(ErrorDuplicateIdentifier);
            return false;
        }

        if (servoCount_ >= JURVO_RJP_MAX_SERVOS || queueCount_ != 0 || activeCommandValid_)
        {
            reportConfigurationError(servoCount_ >= JURVO_RJP_MAX_SERVOS ? ErrorRegistryFull : ErrorInvalidConfiguration);
            return false;
        }

        for (uint8_t i = 0; i < servoCount_; ++i)
        {
            if (servos_[i].pin == pin)
            {
                reportConfigurationError(ErrorDuplicatePin);
                return false;
            }
        }

        if (minimum >= maximum || between <= minimum || between >= maximum || maximum > 99999UL || minimum > 99999UL || pip == 0 || pip > 99999UL || minimumPulseUs == 0 || minimumPulseUs >= maximumPulseUs || maximumPulseUs > 32767U)
        {
            reportConfigurationError(pip == 0 || pip > 99999UL ? ErrorInvalidPip : ErrorInvalidConfiguration);
            return false;
        }

        ServoEntry &entry = servos_[servoCount_];
        const int channel = entry.driver.attach(pin, minimumPulseUs, maximumPulseUs);
        if (channel == 255)
        {
            reportConfigurationError(ErrorServoAttach);
            return false;
        }

        strcpy(entry.name, validatedName);
        entry.minimum = minimum;
        entry.between = between;
        entry.maximum = maximum;
        entry.current = between;
        entry.pip = pip;
        entry.pin = pin;
        entry.minimumPulseUs = minimumPulseUs;
        entry.maximumPulseUs = maximumPulseUs;
        entry.attached = true;
        writeServoAngle(servoCount_, between);
        ++servoCount_;
        lastError_ = 0;
        return true;
    }

    bool RJP::newFunction(const char *name, int32_t defaultValue, FunctionCallback callback, void *context)
    {
        char validatedName[JURVO_RJP_MAX_NAME_LENGTH + 1];

        if (!validateIdentifier(name, validatedName, true))
        {
            if (name != nullptr && strlen(name) > JURVO_RJP_MAX_NAME_LENGTH)
            {
                reportConfigurationError(ErrorNameTooLong);
            }
            else
            {
                reportConfigurationError(ErrorInvalidIdentifier);
            }
            return false;
        }

        if (callback == nullptr)
        {
            reportConfigurationError(ErrorInvalidConfiguration);
            return false;
        }

        if (findFunction(validatedName) >= 0)
        {
            reportConfigurationError(ErrorDuplicateIdentifier);
            return false;
        }

        if (functionCount_ >= JURVO_RJP_MAX_FUNCTIONS || queueCount_ != 0 || activeCommandValid_)
        {
            reportConfigurationError(functionCount_ >= JURVO_RJP_MAX_FUNCTIONS ? ErrorRegistryFull : ErrorInvalidConfiguration);
            return false;
        }

        FunctionEntry &entry = functions_[functionCount_];
        strcpy(entry.name, validatedName);
        entry.defaultValue = defaultValue;
        entry.callback = callback;
        entry.context = context;
        ++functionCount_;
        lastError_ = 0;
        return true;
    }

    bool RJP::newMacro(const char *name, int32_t amount, bool inPip)
    {
        char validatedName[JURVO_RJP_MAX_NAME_LENGTH + 1];

        if (!validateIdentifier(name, validatedName, true))
        {
            if (name != nullptr && strlen(name) > JURVO_RJP_MAX_NAME_LENGTH)
            {
                reportConfigurationError(ErrorNameTooLong);
            }
            else
            {
                reportConfigurationError(ErrorInvalidIdentifier);
            }
            return false;
        }

        if (findMacro(validatedName) >= 0)
        {
            reportConfigurationError(ErrorDuplicateIdentifier);
            return false;
        }

        if (macroCount_ >= JURVO_RJP_MAX_MACROS || queueCount_ != 0 || activeCommandValid_)
        {
            reportConfigurationError(macroCount_ >= JURVO_RJP_MAX_MACROS ? ErrorRegistryFull : ErrorInvalidConfiguration);
            return false;
        }

        const int64_t magnitude = amount < 0 ? -static_cast<int64_t>(amount) : static_cast<int64_t>(amount);
        if (amount == 0 || (!inPip && magnitude > 99999LL))
        {
            reportConfigurationError(ErrorInvalidMacroAmount);
            return false;
        }

        MacroEntry &entry = macros_[macroCount_];
        strcpy(entry.name, validatedName);
        entry.amount = amount;
        entry.inPip = inPip;
        ++macroCount_;
        lastError_ = 0;
        return true;
    }

    bool RJP::setDefaultPip(Angle pip)
    {
        if (pip == 0 || pip > 99999UL)
        {
            reportConfigurationError(ErrorInvalidPip);
            return false;
        }
        defaultPip_ = pip;
        lastError_ = 0;
        return true;
    }

    bool RJP::setServoPip(const char *name, Angle pip)
    {
        if (pip == 0 || pip > 99999UL)
        {
            reportConfigurationError(ErrorInvalidPip);
            return false;
        }

        if (queueCount_ != 0 || activeCommandValid_)
        {
            reportConfigurationError(ErrorInvalidConfiguration);
            return false;
        }

        const int16_t index = findServo(name);
        if (index < 0)
        {
            reportConfigurationError(ErrorUnknownServo);
            return false;
        }

        servos_[static_cast<uint8_t>(index)].pip = pip;
        lastError_ = 0;
        return true;
    }

    RJP::Angle RJP::defaultPip() const
    {
        return defaultPip_;
    }

    RJP::Angle RJP::servoPip(const char *name) const
    {
        const int16_t index = findServo(name);
        return index < 0 ? UINT32_MAX : servos_[static_cast<uint8_t>(index)].pip;
    }

    uint8_t RJP::servoCount() const
    {
        return servoCount_;
    }

    uint8_t RJP::functionCount() const
    {
        return functionCount_;
    }

    uint8_t RJP::macroCount() const
    {
        return macroCount_;
    }

    int16_t RJP::lastError() const
    {
        return lastError_;
    }

    RJP::Angle RJP::degree(float value)
    {
        if (!(value >= 0.0f) || value > 999.99f)
        {
            return UINT32_MAX;
        }
        const float scaled = value * 100.0f;
        const uint32_t result = static_cast<uint32_t>(scaled + 0.5f);
        return result <= 99999UL ? result : UINT32_MAX;
    }

    int32_t RJP::delta(float value)
    {
        if (!(value >= -999.99f && value <= 999.99f))
        {
            return INT32_MIN;
        }
        const float scaled = value * 100.0f;
        const int32_t result = static_cast<int32_t>(scaled >= 0.0f ? scaled + 0.5f : scaled - 0.5f);
        return result;
    }

    void RJP::consume(char value)
    {
        parserLastByteAt_ = millis();

        if (parserState_ == StateDiscard)
        {
            if (value == ';')
            {
                resetParser();
            }
            return;
        }

        if (parserState_ == StateIdle)
        {
            if (value == ' ' || value == '\t' || value == '\r' || value == '\n')
            {
                return;
            }
            if (value == ';')
            {
                emitError(ErrorEmptyCommand);
                resetParser();
                return;
            }
            if (value == '?')
            {
                parserState_ = StateQueryStart;
                return;
            }
            if (value == '\\')
            {
                nameLength_ = 0;
                nameBuffer_[0] = '\0';
                parserState_ = StateFunctionName;
                return;
            }
            if (value == '[')
            {
                clearNumber();
                tokenLength_ = 0;
                tokenBuffer_[0] = '\0';
                parserState_ = StateAbsoluteStart;
                return;
            }
            if (value == '(')
            {
                clearNumber();
                parsedRelativeAngleSpecified_ = false;
                parserState_ = StateRelativeAngleStart;
                return;
            }
            if (value == '$')
            {
                parsedAllServos_ = true;
                parserState_ = StateRelativeAfterTarget;
                return;
            }
            if (value >= 'A' && value <= 'Z')
            {
                parsedAllServos_ = false;
                startName(value);
                parserState_ = StateRelativeServoName;
                return;
            }
            reject(ErrorSyntax, value);
            return;
        }

        switch (parserState_)
        {
        case StateQueryStart:
            if (value == '$')
            {
                queryTargetKind_ = 1;
                parserState_ = StateQueryDollarEnd;
                return;
            }
            if (value == '\\')
            {
                parserState_ = StateQueryFunctionEnd;
                return;
            }
            if (value >= 'A' && value <= 'Z')
            {
                startName(value);
                queryTargetKind_ = 0;
                parserState_ = StateQueryServoName;
                return;
            }
            reject(ErrorSyntax, value);
            return;

        case StateQueryServoName:
            if (value >= 'A' && value <= 'Z')
            {
                if (!appendName(value))
                {
                    reject(ErrorNameTooLong, value);
                }
                return;
            }
            if (value == '.')
            {
                if (findServo(nameBuffer_) < 0)
                {
                    reject(ErrorUnknownServo, value);
                    return;
                }
                parserState_ = StateQueryAttributeStart;
                return;
            }
            reject(ErrorSyntax, value);
            return;

        case StateQueryDollarEnd:
            if (value == '.')
            {
                parserState_ = StateQueryAttributeStart;
                return;
            }
            if (value == ';')
            {
                finishServoListQuery();
                resetParser();
                return;
            }
            reject(ErrorSyntax, value);
            return;

        case StateQueryFunctionEnd:
            if (value == ';')
            {
                finishFunctionListQuery();
                resetParser();
            }
            else
            {
                reject(ErrorSyntax, value);
            }
            return;

        case StateQueryAttributeStart:
            if (value >= 'a' && value <= 'z')
            {
                startToken(value);
                parserState_ = StateQueryAttribute;
                return;
            }
            reject(ErrorInvalidAttribute, value);
            return;

        case StateQueryAttribute:
            if (value >= 'a' && value <= 'z')
            {
                if (!appendToken(value))
                {
                    reject(ErrorInvalidAttribute, value);
                }
                return;
            }
            if (value == ';')
            {
                if (strcmp(tokenBuffer_, "min") == 0)
                {
                    queryAttribute_ = 1;
                }
                else if (strcmp(tokenBuffer_, "mid") == 0)
                {
                    queryAttribute_ = 2;
                }
                else if (strcmp(tokenBuffer_, "max") == 0)
                {
                    queryAttribute_ = 3;
                }
                else if (strcmp(tokenBuffer_, "pin") == 0)
                {
                    queryAttribute_ = 4;
                }
                else if (strcmp(tokenBuffer_, "pip") == 0)
                {
                    queryAttribute_ = 5;
                }
                else
                {
                    emitError(ErrorInvalidAttribute);
                    resetParser();
                    return;
                }
                finishQuery(queryAttribute_);
                resetParser();
                return;
            }
            reject(ErrorInvalidAttribute, value);
            return;

        case StateFunctionName:
            if (value >= 'a' && value <= 'z')
            {
                if (!appendName(value))
                {
                    reject(ErrorNameTooLong, value);
                }
                return;
            }
            if (value == ';' || value == '-' || (value >= '0' && value <= '9'))
            {
                finishFunctionNameAndReprocess(value);
                return;
            }
            reject(ErrorInvalidIdentifier, value);
            return;

        case StateFunctionNumber:
            if (value == '-' || (value >= '0' && value <= '9'))
            {
                if (!appendFunctionNumber(value))
                {
                    reject(ErrorFunctionInput, value);
                }
                return;
            }
            if (value == ';')
            {
                if (!finishFunctionNumber(parsedFunctionValue_))
                {
                    reject(ErrorFunctionInput, value);
                    return;
                }
                enqueueParsedFunction(false);
                resetParser();
                return;
            }
            reject(ErrorFunctionInput, value);
            return;

        case StateAbsoluteStart:
            if (value >= '0' && value <= '9')
            {
                clearNumber();
                const int16_t error = appendNumberDigit(value, true);
                if (error != 0)
                {
                    reject(error, value);
                    return;
                }
                parserState_ = StateAbsoluteNumber;
                return;
            }
            if (value >= 'a' && value <= 'z')
            {
                startToken(value);
                parserState_ = StateAbsoluteWord;
                return;
            }
            reject(ErrorInvalidNumber, value);
            return;

        case StateAbsoluteNumber:
            if ((value >= '0' && value <= '9') || value == '.')
            {
                const int16_t error = value == '.' ? appendNumberPoint() : appendNumberDigit(value, true);
                if (error != 0)
                {
                    reject(error, value);
                }
                return;
            }
            if (value == ']')
            {
                if (!finishAngleNumber(parsedAngle_))
                {
                    reject(ErrorInvalidNumber, value);
                    return;
                }
                parsedTargetKind_ = TargetAbsolute;
                parserState_ = StateAbsoluteServoStart;
                return;
            }
            reject(ErrorInvalidNumber, value);
            return;

        case StateAbsoluteWord:
            if (value >= 'a' && value <= 'z')
            {
                if (!appendToken(value))
                {
                    reject(ErrorSyntax, value);
                }
                return;
            }
            if (value == ']')
            {
                if (strcmp(tokenBuffer_, "min") == 0)
                {
                    parsedTargetKind_ = TargetMinimum;
                }
                else if (strcmp(tokenBuffer_, "mid") == 0)
                {
                    parsedTargetKind_ = TargetBetween;
                }
                else if (strcmp(tokenBuffer_, "max") == 0)
                {
                    parsedTargetKind_ = TargetMaximum;
                }
                else
                {
                    reject(ErrorSyntax, value);
                    return;
                }
                tokenLength_ = 0;
                tokenBuffer_[0] = '\0';
                parserState_ = StateAbsoluteServoStart;
                return;
            }
            reject(ErrorSyntax, value);
            return;

        case StateAbsoluteServoStart:
            if (value == '$')
            {
                parsedAllServos_ = true;
                parserState_ = StateAbsoluteEnd;
                return;
            }
            if (value >= 'A' && value <= 'Z')
            {
                parsedAllServos_ = false;
                startName(value);
                parserState_ = StateAbsoluteServoName;
                return;
            }
            reject(ErrorInvalidIdentifier, value);
            return;

        case StateAbsoluteServoName:
            if (value >= 'A' && value <= 'Z')
            {
                if (!appendName(value))
                {
                    reject(ErrorNameTooLong, value);
                }
                return;
            }
            if (value == ';')
            {
                const int16_t index = findServo(nameBuffer_);
                if (index < 0)
                {
                    reject(ErrorUnknownServo, value);
                    return;
                }
                parsedServoIndex_ = static_cast<uint8_t>(index);
                finishAbsoluteCommand();
                resetParser();
                return;
            }
            reject(ErrorSyntax, value);
            return;

        case StateAbsoluteEnd:
            if (value == ';')
            {
                finishAbsoluteCommand();
                resetParser();
            }
            else
            {
                reject(ErrorSyntax, value);
            }
            return;

        case StateRelativeAngleStart:
            if (value >= '0' && value <= '9')
            {
                clearNumber();
                const int16_t error = appendNumberDigit(value, true);
                if (error != 0)
                {
                    reject(error, value);
                    return;
                }
                parserState_ = StateRelativeAngleNumber;
                return;
            }
            reject(ErrorInvalidNumber, value);
            return;

        case StateRelativeAngleNumber:
            if ((value >= '0' && value <= '9') || value == '.')
            {
                const int16_t error = value == '.' ? appendNumberPoint() : appendNumberDigit(value, true);
                if (error != 0)
                {
                    reject(error, value);
                }
                return;
            }
            if (value == ')')
            {
                if (!finishAngleNumber(parsedAngle_) || parsedAngle_ == 0)
                {
                    reject(ErrorInvalidRelativeAmount, value);
                    return;
                }
                parsedRelativeAngleSpecified_ = true;
                parserState_ = StateRelativeServoStart;
                return;
            }
            reject(ErrorInvalidNumber, value);
            return;

        case StateRelativeServoStart:
            if (value == '$')
            {
                parsedAllServos_ = true;
                parserState_ = StateRelativeAfterTarget;
                return;
            }
            if (value >= 'A' && value <= 'Z')
            {
                parsedAllServos_ = false;
                startName(value);
                parserState_ = StateRelativeServoName;
                return;
            }
            reject(ErrorInvalidIdentifier, value);
            return;

        case StateRelativeServoName:
            if (value >= 'A' && value <= 'Z')
            {
                if (!appendName(value))
                {
                    reject(ErrorNameTooLong, value);
                }
                return;
            }
            {
                const int16_t index = findServo(nameBuffer_);
                if (index < 0)
                {
                    reject(ErrorUnknownServo, value);
                    return;
                }
                parsedServoIndex_ = static_cast<uint8_t>(index);
            }
            processRelativeSuffix(value);
            return;

        case StateRelativeAfterTarget:
            processRelativeSuffix(value);
            return;

        case StateRelativeDirectionStart:
            if (value == '+')
            {
                parsedRelativeNegative_ = false;
                parserState_ = StateRelativeDirectionValue;
                return;
            }
            if (value == '-')
            {
                parsedRelativeNegative_ = true;
                parserState_ = StateRelativeDirectionValue;
                return;
            }
            reject(ErrorInvalidDirection, value);
            return;

        case StateRelativeDirectionValue:
            if (value == ')')
            {
                if (parsedRelativeAngleSpecified_)
                {
                    parsedRelativeKind_ = RelativeDegrees;
                    parsedRelativeAmount_ = parsedRelativeNegative_ ? -static_cast<int32_t>(parsedAngle_) : static_cast<int32_t>(parsedAngle_);
                }
                else
                {
                    parsedRelativeKind_ = RelativePips;
                    parsedRelativeAmount_ = parsedRelativeNegative_ ? -1 : 1;
                }
                parserState_ = StateRelativeCommandEnd;
                return;
            }
            if (value >= '0' && value <= '9')
            {
                if (parsedRelativeAngleSpecified_)
                {
                    reject(ErrorInvalidRelativeAmount, value);
                    return;
                }
                parsedPipMagnitude_ = 0;
                parsedPipDigits_ = 0;
                if (!appendPipDigit(value))
                {
                    reject(ErrorNumberOverflow, value);
                    return;
                }
                parserState_ = StateRelativePipCount;
                return;
            }
            reject(ErrorInvalidDirection, value);
            return;

        case StateRelativePipCount:
            if (value >= '0' && value <= '9')
            {
                if (!appendPipDigit(value))
                {
                    reject(ErrorNumberOverflow, value);
                }
                return;
            }
            if (value == ')')
            {
                int32_t count = 0;
                if (!finishPipCount(count))
                {
                    reject(ErrorInvalidRelativeAmount, value);
                    return;
                }
                parsedRelativeKind_ = RelativePips;
                parsedRelativeAmount_ = count;
                parserState_ = StateRelativeCommandEnd;
                return;
            }
            reject(ErrorInvalidRelativeAmount, value);
            return;

        case StateRelativeCommandEnd:
            if (value == ';')
            {
                finishRelativeCommand(parsedRelativeKind_, parsedRelativeAmount_);
                resetParser();
            }
            else
            {
                reject(ErrorSyntax, value);
            }
            return;

        case StateRelativeMacroStart:
            if (value >= 'a' && value <= 'z')
            {
                startToken(value);
                parserState_ = StateRelativeMacroName;
                return;
            }
            reject(ErrorInvalidIdentifier, value);
            return;

        case StateRelativeMacroName:
            if (value >= 'a' && value <= 'z')
            {
                if (!appendToken(value))
                {
                    reject(ErrorNameTooLong, value);
                }
                return;
            }
            if (value == '>')
            {
                parserState_ = StateRelativeAfterMacro;
                return;
            }
            reject(ErrorSyntax, value);
            return;

        case StateRelativeAfterMacro:
            if (value == ';')
            {
                finishMacroCommand();
                resetParser();
            }
            else
            {
                reject(ErrorSyntax, value);
            }
            return;

        case StateIdle:
        case StateDiscard:
        default:
            reject(ErrorSyntax, value);
            return;
        }
    }

    void RJP::resetParser()
    {
        parserState_ = StateIdle;
        nameLength_ = 0;
        nameBuffer_[0] = '\0';
        tokenLength_ = 0;
        tokenBuffer_[0] = '\0';
        parsedFunctionValue_ = 0;
        resetFunctionNumber();
        resetMovementParse();
        queryTargetKind_ = 0;
        queryAttribute_ = 0;
        clearNumber();
    }

    void RJP::resetMovementParse()
    {
        parsedTargetKind_ = TargetAbsolute;
        parsedAngle_ = 0;
        parsedRelativeAngleSpecified_ = false;
        parsedAllServos_ = false;
        parsedServoIndex_ = 0;
        parsedRelativeNegative_ = false;
        parsedRelativeKind_ = RelativeDegrees;
        parsedRelativeAmount_ = 0;
        parsedPipMagnitude_ = 0;
        parsedPipDigits_ = 0;
    }

    void RJP::reject(int16_t error, char current)
    {
        emitError(error);
        parserState_ = StateDiscard;
        if (current == ';')
        {
            resetParser();
        }
    }

    void RJP::emitError(int16_t error)
    {
        lastError_ = error;
        if (stream_ != nullptr)
        {
            stream_->println(static_cast<int>(error));
        }
    }

    void RJP::reportConfigurationError(int16_t error)
    {
        lastError_ = error;
    }

    bool RJP::enqueue(const Command &command)
    {
        if (queueCount_ >= JURVO_RJP_MAX_QUEUED_COMMANDS)
        {
            emitError(ErrorQueueFull);
            return false;
        }
        queue_[queueTail_] = command;
        queueTail_ = static_cast<uint8_t>((queueTail_ + 1U) % JURVO_RJP_MAX_QUEUED_COMMANDS);
        ++queueCount_;
        lastError_ = 0;
        return true;
    }

    void RJP::enqueueParsedFunction(bool useDefault)
    {
        const int16_t index = findFunction(nameBuffer_);
        if (index < 0)
        {
            emitError(ErrorUnknownFunction);
            return;
        }

        Command command;
        command.type = JobFunction;
        command.allServos = false;
        command.relative = false;
        command.servoIndex = 0;
        command.targetKind = TargetAbsolute;
        command.angle = 0;
        command.relativeKind = RelativeDegrees;
        command.relativeAmount = 0;
        command.functionIndex = static_cast<uint8_t>(index);
        command.functionValue = useDefault ? functions_[static_cast<uint8_t>(index)].defaultValue : parsedFunctionValue_;
        command.queryAttribute = 0;
        enqueue(command);
    }

    void RJP::finishAbsoluteCommand()
    {
        if (servoCount_ == 0)
        {
            emitError(ErrorNoServos);
            return;
        }

        if (parsedAllServos_)
        {
            for (uint8_t i = 0; i < servoCount_; ++i)
            {
                const Angle target = targetForServo(i, parsedTargetKind_, parsedAngle_);
                if (target < servos_[i].minimum || target > servos_[i].maximum)
                {
                    emitError(ErrorAngleOutOfRange);
                    return;
                }
            }
        }
        else
        {
            if (parsedServoIndex_ >= servoCount_)
            {
                emitError(ErrorUnknownServo);
                return;
            }
            const Angle target = targetForServo(parsedServoIndex_, parsedTargetKind_, parsedAngle_);
            if (target < servos_[parsedServoIndex_].minimum || target > servos_[parsedServoIndex_].maximum)
            {
                emitError(ErrorAngleOutOfRange);
                return;
            }
        }

        Command command;
        command.type = JobMotion;
        command.allServos = parsedAllServos_;
        command.relative = false;
        command.servoIndex = parsedServoIndex_;
        command.targetKind = parsedTargetKind_;
        command.angle = parsedAngle_;
        command.relativeKind = RelativeDegrees;
        command.relativeAmount = 0;
        command.functionIndex = 0;
        command.functionValue = 0;
        command.queryAttribute = 0;
        enqueue(command);
    }

    void RJP::finishRelativeCommand(RelativeKind kind, int32_t amount)
    {
        if (servoCount_ == 0)
        {
            emitError(ErrorNoServos);
            return;
        }
        if (amount == 0)
        {
            emitError(ErrorInvalidRelativeAmount);
            return;
        }
        if (!parsedAllServos_ && parsedServoIndex_ >= servoCount_)
        {
            emitError(ErrorUnknownServo);
            return;
        }

        Command command;
        command.type = JobMotion;
        command.allServos = parsedAllServos_;
        command.relative = true;
        command.servoIndex = parsedServoIndex_;
        command.targetKind = TargetAbsolute;
        command.angle = 0;
        command.relativeKind = kind;
        command.relativeAmount = amount;
        command.functionIndex = 0;
        command.functionValue = 0;
        command.queryAttribute = 0;
        enqueue(command);
    }

    void RJP::finishMacroCommand()
    {
        if (parsedRelativeAngleSpecified_)
        {
            emitError(ErrorMacroConflict);
            return;
        }

        const int16_t index = findMacro(tokenBuffer_);
        if (index < 0)
        {
            emitError(ErrorUnknownMacro);
            return;
        }

        const MacroEntry &macro = macros_[static_cast<uint8_t>(index)];
        finishRelativeCommand(macro.inPip ? RelativePips : RelativeDegrees, macro.amount);
    }

    void RJP::finishQuery(uint8_t attribute)
    {
        Command command;
        command.type = JobServoAttribute;
        command.allServos = queryTargetKind_ == 1;
        command.relative = false;
        command.servoIndex = 0;
        command.targetKind = TargetAbsolute;
        command.angle = 0;
        command.relativeKind = RelativeDegrees;
        command.relativeAmount = 0;
        command.functionIndex = 0;
        command.functionValue = 0;
        command.queryAttribute = attribute;

        if (!command.allServos)
        {
            const int16_t index = findServo(nameBuffer_);
            if (index < 0)
            {
                emitError(ErrorUnknownServo);
                return;
            }
            command.servoIndex = static_cast<uint8_t>(index);
        }

        enqueue(command);
    }

    void RJP::finishServoListQuery()
    {
        Command command;
        command.type = JobServoList;
        command.allServos = false;
        command.relative = false;
        command.servoIndex = 0;
        command.targetKind = TargetAbsolute;
        command.angle = 0;
        command.relativeKind = RelativeDegrees;
        command.relativeAmount = 0;
        command.functionIndex = 0;
        command.functionValue = 0;
        command.queryAttribute = 0;
        enqueue(command);
    }

    void RJP::finishFunctionListQuery()
    {
        Command command;
        command.type = JobFunctionList;
        command.allServos = false;
        command.relative = false;
        command.servoIndex = 0;
        command.targetKind = TargetAbsolute;
        command.angle = 0;
        command.relativeKind = RelativeDegrees;
        command.relativeAmount = 0;
        command.functionIndex = 0;
        command.functionValue = 0;
        command.queryAttribute = 0;
        enqueue(command);
    }

    void RJP::serviceQueue()
    {
        uint16_t completedJobs = 0;
        const uint16_t completionLimit = static_cast<uint16_t>(JURVO_RJP_MAX_QUEUED_COMMANDS) + 1U;

        while (completedJobs < completionLimit)
        {
            if (!activeCommandValid_)
            {
                if (queueCount_ == 0)
                {
                    return;
                }
                activeCommand_ = queue_[queueHead_];
                queueHead_ = static_cast<uint8_t>((queueHead_ + 1U) % JURVO_RJP_MAX_QUEUED_COMMANDS);
                --queueCount_;
                activeCommandValid_ = true;
            }

            if (activeCommand_.type == JobFunction)
            {
                FunctionEntry &function = functions_[activeCommand_.functionIndex];
                if (!function.callback(activeCommand_.functionValue, function.context))
                {
                    emitError(ErrorFunctionRejected);
                }
                else
                {
                    lastError_ = 0;
                }
                activeCommandValid_ = false;
                ++completedJobs;
                continue;
            }

            if (activeCommand_.type == JobServoList)
            {
                if (stream_ != nullptr)
                {
                    for (uint8_t i = 0; i < servoCount_; ++i)
                    {
                        if (i != 0)
                        {
                            stream_->print(' ');
                        }
                        stream_->print(servos_[i].name);
                    }
                    stream_->println();
                }
                lastError_ = 0;
                activeCommandValid_ = false;
                ++completedJobs;
                continue;
            }

            if (activeCommand_.type == JobFunctionList)
            {
                if (stream_ != nullptr)
                {
                    for (uint8_t i = 0; i < functionCount_; ++i)
                    {
                        if (i != 0)
                        {
                            stream_->print(' ');
                        }
                        stream_->print(functions_[i].name);
                    }
                    stream_->println();
                }
                lastError_ = 0;
                activeCommandValid_ = false;
                ++completedJobs;
                continue;
            }

            if (activeCommand_.type == JobServoAttribute)
            {
                if (stream_ != nullptr)
                {
                    const uint8_t beginIndex = activeCommand_.allServos ? 0 : activeCommand_.servoIndex;
                    const uint8_t endIndex = activeCommand_.allServos ? servoCount_ : static_cast<uint8_t>(activeCommand_.servoIndex + 1U);
                    for (uint8_t i = beginIndex; i < endIndex; ++i)
                    {
                        if (i != beginIndex)
                        {
                            stream_->print(' ');
                        }
                        if (activeCommand_.queryAttribute == 1)
                        {
                            printAngle(servos_[i].minimum);
                        }
                        else if (activeCommand_.queryAttribute == 2)
                        {
                            printAngle(servos_[i].between);
                        }
                        else if (activeCommand_.queryAttribute == 3)
                        {
                            printAngle(servos_[i].maximum);
                        }
                        else if (activeCommand_.queryAttribute == 4)
                        {
                            printUnsigned(servos_[i].pin);
                        }
                        else
                        {
                            printAngle(servos_[i].pip);
                        }
                    }
                    stream_->println();
                }
                lastError_ = 0;
                activeCommandValid_ = false;
                ++completedJobs;
                continue;
            }

            bool valid = true;
            if (activeCommand_.allServos)
            {
                for (uint8_t i = 0; i < servoCount_; ++i)
                {
                    Angle target = 0;
                    if (!calculateTarget(i, activeCommand_, target))
                    {
                        valid = false;
                        break;
                    }
                }
            }
            else
            {
                Angle target = 0;
                valid = calculateTarget(activeCommand_.servoIndex, activeCommand_, target);
            }

            if (!valid)
            {
                emitError(ErrorAngleOutOfRange);
                activeCommandValid_ = false;
                ++completedJobs;
                continue;
            }

            if (activeCommand_.allServos)
            {
                for (uint8_t i = 0; i < servoCount_; ++i)
                {
                    Angle target = 0;
                    calculateTarget(i, activeCommand_, target);
                    servos_[i].current = target;
                    writeServoAngle(i, target);
                }
            }
            else
            {
                Angle target = 0;
                calculateTarget(activeCommand_.servoIndex, activeCommand_, target);
                servos_[activeCommand_.servoIndex].current = target;
                writeServoAngle(activeCommand_.servoIndex, target);
            }

            lastError_ = 0;
            activeCommandValid_ = false;
            ++completedJobs;
        }
    }

    bool RJP::calculateTarget(uint8_t servoIndex, const Command &command, Angle &target) const
    {
        if (servoIndex >= servoCount_)
        {
            return false;
        }

        const ServoEntry &servo = servos_[servoIndex];
        if (command.type != JobMotion)
        {
            return false;
        }

        if (!command.relative)
        {
            target = targetForServo(servoIndex, command.targetKind, command.angle);
        }
        else
        {
            int64_t displacement = static_cast<int64_t>(command.relativeAmount);
            if (command.relativeKind == RelativePips)
            {
                displacement *= static_cast<int64_t>(servo.pip);
            }
            const int64_t candidate = static_cast<int64_t>(servo.current) + displacement;
            if (candidate < static_cast<int64_t>(servo.minimum) || candidate > static_cast<int64_t>(servo.maximum))
            {
                return false;
            }
            target = static_cast<Angle>(candidate);
        }

        return target >= servo.minimum && target <= servo.maximum;
    }

    void RJP::writeServoAngle(uint8_t servoIndex, Angle angle)
    {
        ServoEntry &entry = servos_[servoIndex];
        if (!entry.attached || entry.maximum <= entry.minimum)
        {
            return;
        }

        const uint32_t angleOffset = angle - entry.minimum;
        const uint32_t angleRange = entry.maximum - entry.minimum;
        const uint32_t pulseRange = static_cast<uint32_t>(entry.maximumPulseUs - entry.minimumPulseUs);
        const uint32_t scaled = angleOffset * pulseRange;
        const uint32_t pulseOffset = static_cast<uint32_t>((scaled + angleRange / 2U) / angleRange);
        const uint32_t pulse = static_cast<uint32_t>(entry.minimumPulseUs) + pulseOffset;
        entry.driver.writeMicroseconds(static_cast<int>(pulse));
    }

    RJP::Angle RJP::targetForServo(uint8_t servoIndex, TargetKind kind, Angle absolute) const
    {
        const ServoEntry &entry = servos_[servoIndex];
        if (kind == TargetMinimum)
        {
            return entry.minimum;
        }
        if (kind == TargetBetween)
        {
            return entry.between;
        }
        if (kind == TargetMaximum)
        {
            return entry.maximum;
        }
        return absolute;
    }

    void RJP::printAngle(Angle angle)
    {
        if (stream_ == nullptr)
        {
            return;
        }
        printUnsigned(angle / 100UL);
        stream_->print('.');
        const uint8_t fraction = static_cast<uint8_t>(angle % 100UL);
        if (fraction < 10U)
        {
            stream_->print('0');
        }
        stream_->print(static_cast<unsigned int>(fraction));
    }

    void RJP::printUnsigned(uint32_t value)
    {
        if (stream_ != nullptr)
        {
            stream_->print(static_cast<unsigned long>(value));
        }
    }

    int16_t RJP::findServo(const char *name) const
    {
        if (name == nullptr)
        {
            return -1;
        }
        for (uint8_t i = 0; i < servoCount_; ++i)
        {
            if (strcmp(servos_[i].name, name) == 0)
            {
                return static_cast<int16_t>(i);
            }
        }
        return -1;
    }

    int16_t RJP::findFunction(const char *name) const
    {
        if (name == nullptr)
        {
            return -1;
        }
        for (uint8_t i = 0; i < functionCount_; ++i)
        {
            if (strcmp(functions_[i].name, name) == 0)
            {
                return static_cast<int16_t>(i);
            }
        }
        return -1;
    }

    int16_t RJP::findMacro(const char *name) const
    {
        if (name == nullptr)
        {
            return -1;
        }
        for (uint8_t i = 0; i < macroCount_; ++i)
        {
            if (strcmp(macros_[i].name, name) == 0)
            {
                return static_cast<int16_t>(i);
            }
        }
        return -1;
    }

    bool RJP::validateIdentifier(const char *source, char *destination, bool functionName) const
    {
        if (source == nullptr || destination == nullptr || source[0] == '\0')
        {
            return false;
        }

        const size_t length = strlen(source);
        if (length > JURVO_RJP_MAX_NAME_LENGTH)
        {
            return false;
        }

        for (size_t i = 0; i < length; ++i)
        {
            const char value = source[i];
            if (functionName)
            {
                if (value < 'a' || value > 'z')
                {
                    return false;
                }
            }
            else if (value < 'A' || value > 'Z')
            {
                return false;
            }
        }

        memcpy(destination, source, length + 1U);
        return true;
    }

    void RJP::clearNumber()
    {
        number_.whole = 0;
        number_.wholeDigits = 0;
        number_.fraction = 0;
        number_.fractionDigits = 0;
        number_.decimalPoint = false;
    }

    int16_t RJP::appendNumberDigit(char value, bool allowDecimal)
    {
        if (value < '0' || value > '9')
        {
            return ErrorInvalidNumber;
        }

        const uint8_t digit = static_cast<uint8_t>(value - '0');
        if (number_.decimalPoint)
        {
            if (!allowDecimal || number_.fractionDigits >= 2U)
            {
                return ErrorInvalidNumber;
            }
            number_.fraction = static_cast<uint8_t>(number_.fraction * 10U + digit);
            ++number_.fractionDigits;
            return 0;
        }

        if (number_.wholeDigits >= 10U || number_.whole > (UINT32_MAX - digit) / 10UL)
        {
            return ErrorNumberOverflow;
        }
        number_.whole = number_.whole * 10U + static_cast<uint32_t>(digit);
        ++number_.wholeDigits;
        return 0;
    }

    int16_t RJP::appendNumberPoint()
    {
        if (number_.decimalPoint || number_.wholeDigits == 0)
        {
            return ErrorInvalidNumber;
        }
        number_.decimalPoint = true;
        return 0;
    }

    bool RJP::finishAngleNumber(Angle &result) const
    {
        if (number_.wholeDigits == 0 || (number_.decimalPoint && number_.fractionDigits == 0U))
        {
            return false;
        }
        if (number_.whole > 999UL)
        {
            return false;
        }
        uint8_t fraction = number_.fraction;
        if (number_.decimalPoint && number_.fractionDigits == 1U)
        {
            fraction = static_cast<uint8_t>(fraction * 10U);
        }
        result = number_.whole * 100U + static_cast<Angle>(fraction);
        return result <= 99999UL;
    }

    void RJP::resetFunctionNumber()
    {
        functionMagnitude_ = 0;
        functionDigits_ = 0;
        functionNegative_ = false;
        functionSignSeen_ = false;
    }

    bool RJP::appendFunctionNumber(char value)
    {
        if (value == '-')
        {
            if (functionSignSeen_ || functionDigits_ != 0U)
            {
                return false;
            }
            functionSignSeen_ = true;
            functionNegative_ = true;
            return true;
        }

        if (value < '0' || value > '9' || functionDigits_ >= 10U)
        {
            return false;
        }

        const uint8_t digit = static_cast<uint8_t>(value - '0');
        const uint32_t maximum = functionNegative_ ? 2147483648UL : 2147483647UL;
        if (functionMagnitude_ > (maximum - digit) / 10UL)
        {
            return false;
        }

        functionMagnitude_ = functionMagnitude_ * 10U + static_cast<uint32_t>(digit);
        ++functionDigits_;
        return true;
    }

    bool RJP::finishFunctionNumber(int32_t &result) const
    {
        if (functionDigits_ == 0U)
        {
            return false;
        }
        if (functionNegative_)
        {
            if (functionMagnitude_ == 2147483648UL)
            {
                result = INT32_MIN;
            }
            else
            {
                result = -static_cast<int32_t>(functionMagnitude_);
            }
        }
        else
        {
            result = static_cast<int32_t>(functionMagnitude_);
        }
        return true;
    }

    bool RJP::appendPipDigit(char value)
    {
        if (value < '0' || value > '9' || parsedPipDigits_ >= 10U)
        {
            return false;
        }

        const uint8_t digit = static_cast<uint8_t>(value - '0');
        const uint32_t maximum = parsedRelativeNegative_ ? 2147483648UL : 2147483647UL;
        if (parsedPipMagnitude_ > (maximum - digit) / 10UL)
        {
            return false;
        }

        parsedPipMagnitude_ = parsedPipMagnitude_ * 10U + static_cast<uint32_t>(digit);
        ++parsedPipDigits_;
        return true;
    }

    bool RJP::finishPipCount(int32_t &result) const
    {
        if (parsedPipDigits_ == 0U || parsedPipMagnitude_ == 0U)
        {
            return false;
        }
        if (parsedRelativeNegative_)
        {
            if (parsedPipMagnitude_ == 2147483648UL)
            {
                result = INT32_MIN;
            }
            else
            {
                result = -static_cast<int32_t>(parsedPipMagnitude_);
            }
        }
        else
        {
            result = static_cast<int32_t>(parsedPipMagnitude_);
        }
        return true;
    }

    void RJP::startToken(char value)
    {
        tokenLength_ = 1;
        tokenBuffer_[0] = value;
        tokenBuffer_[1] = '\0';
    }

    bool RJP::appendToken(char value)
    {
        if (tokenLength_ >= JURVO_RJP_MAX_NAME_LENGTH)
        {
            return false;
        }
        tokenBuffer_[tokenLength_++] = value;
        tokenBuffer_[tokenLength_] = '\0';
        return true;
    }

    void RJP::startName(char value)
    {
        nameLength_ = 1;
        nameBuffer_[0] = value;
        nameBuffer_[1] = '\0';
    }

    bool RJP::appendName(char value)
    {
        if (nameLength_ >= JURVO_RJP_MAX_NAME_LENGTH)
        {
            return false;
        }
        nameBuffer_[nameLength_++] = value;
        nameBuffer_[nameLength_] = '\0';
        return true;
    }

    void RJP::processRelativeSuffix(char value)
    {
        if (value == '(')
        {
            parserState_ = StateRelativeDirectionStart;
            parsedRelativeNegative_ = false;
            parsedPipMagnitude_ = 0;
            parsedPipDigits_ = 0;
            return;
        }
        if (value == '<')
        {
            if (parsedRelativeAngleSpecified_)
            {
                reject(ErrorMacroConflict, value);
                return;
            }
            tokenLength_ = 0;
            tokenBuffer_[0] = '\0';
            parserState_ = StateRelativeMacroStart;
            return;
        }
        reject(ErrorSyntax, value);
    }

    void RJP::finishFunctionNameAndReprocess(char value)
    {
        if (nameLength_ == 0)
        {
            reject(ErrorInvalidIdentifier, value);
            return;
        }

        if (findFunction(nameBuffer_) < 0)
        {
            reject(ErrorUnknownFunction, value);
            return;
        }

        if (value == ';')
        {
            enqueueParsedFunction(true);
            resetParser();
            return;
        }

        resetFunctionNumber();
        if (!appendFunctionNumber(value))
        {
            reject(ErrorFunctionInput, value);
            return;
        }
        parserState_ = StateFunctionNumber;
    }

}
