#include "indep/src/speech/mgr.hpp"
#include "indep/src/speech/SEDWedge.hpp"
#include "indep/inc/CarInfo.hpp"

#include <cmath>
#include <cstdint>

namespace hp2::frontend {
WorldSpeechResult worldSpeechDescribeSelectedCar(WorldSpeechManager* manager,
    const CarInfoResource& cars,int32_t model)
{
    if(!manager || !manager->messages || !manager->messages->engine || model<0 ||
       static_cast<std::size_t>(model)>=cars.Count())return WORLD_SPEECH_INVALID_BINDING;
    const auto& car=cars.Car(static_cast<std::size_t>(model));
    if(car.bodyCategory==2)return WORLD_SPEECH_SUPPRESSED;
    auto* engine=manager->messages->engine;
    int32_t source=cars.OriginalModel(static_cast<std::size_t>(model));
    if(car.originalModelCode>=0)for(std::size_t i=0;i<CarInfoResource::CarCount;++i)
        if(cars.Car(i).name==car.presentationName){source=static_cast<int32_t>(i);break;}
    const auto description=static_cast<uint32_t>(worldSpeechConvertCarTypeToDescription(source));
    if(!description)return WORLD_SPEECH_SUPPRESSED;
    const auto hasDescription=[&](uint16_t id) {
        const auto* bank=spchBankGet(&engine->banks,spchBankFind(&engine->banks,id));
        if(!bank)return false;
        for(uint32_t i=0;i<bank->bytes[5];++i) {
            SpeechSample sample{};
            if(spchUnpackSample(bank,static_cast<int32_t>(i),&sample) && sample.bytes &&
               sample.parameterCount==1 && sample.parameters[0]<32 &&
               (description&(uint32_t{1}<<sample.parameters[0])))return true;
        }
        return false;
    };
    // Authored English BAN identities: carDescript=0283, HP=02B8,
    // CopCarDescript=0348. Matching includes the actual sample attribute.
    const bool police=car.bodyCategory==1 && cars.Car(static_cast<std::size_t>(source)).bodyCategory==1;
    if(police) {
        if(!hasDescription(0x0348))return WORLD_SPEECH_SUPPRESSED;
        (void)spchAddEventV(engine,0xd3,&description,1);
    }else {
        const bool nfs=car.pursuitConfiguration && hasDescription(0x02b8);
        if(!nfs && !hasDescription(0x0283))return WORLD_SPEECH_SUPPRESSED;
        // The PC Spider HP also uses the ordinary description (PC car53).
        // Its release donor is Challenge Version; that is a different car.
        const uint32_t parameters[]{nfs?1u:0u,description};
        (void)spchAddEventV(engine,0x92,parameters,2);
    }
    return engine->operationResult==SPEECH_DATABASE_OK ? WORLD_SPEECH_OK:WORLD_SPEECH_INVALID_BINDING;
}
}

// PAL223528..22358C. The result is an authored bit category, not a speed.
int32_t worldSpeechConvertSpeed(float speed)
{
    if (speed < 100.0f) return 0;
    if (340.0f < speed) return 4096;
    const float difference = speed - 100.0f;
    const float scaled = difference * 0.05000000074505806f;
    // The original compiler conversion returns zero for NaN. All finite
    // values reaching it are bounded to [0,12] by the two source branches.
    const std::uint32_t index = std::isnan(scaled) ? 0u : static_cast<std::uint32_t>(scaled);
    return static_cast<std::int32_t>(std::uint32_t{1} << (index & 31u));
}

#include "bware/inc/bWare.hpp"

namespace {
constexpr int32_t carDescriptionCategories[67] = {
    0x1, 0x1, 0x20, 0x20, 0x1, 0x8, 0x8, 0x2,
    0x2, 0x2000000, 0x2000000, 0x40000, 0x40000, 0x80000, 0x80000, 0x100000,
    0x100000, 0x100, 0x100, 0x2000, 0x400, 0x200, 0x20000000, 0x80,
    0x80, 0x4000000, 0x4000000, 0x1000, 0x1000, 0x400000, 0x400000, 0x2,
    0x10, 0x4, 0x20, 0x20000, 0x20000, 0x10000, 0x10000, 0x10,
    0x10, 0x8000, 0x8000, 0x800, 0x800, 0x40, 0x40, 0x4,
    0x4, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0,
    0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0,
    0x0, 0x0, 0x0,
};
constexpr int32_t carUnlockCategories[67] = {
    0x1000, 0x1000, 0x200000, 0x200000, 0x1, 0x10, 0x10, 0x2000,
    0x2000, 0x4000, 0x4000, 0x8000, 0x8000, 0x800, 0x800, 0x1,
    0x1, 0x4, 0x4, 0x40000, 0x40, 0x80, 0x80, 0x200,
    0x200, 0x400000, 0x400000, 0x80000, 0x80000, 0x2, 0x2, 0x2,
    0x10, 0x4, 0x20, 0x10000, 0x10000, 0x20000, 0x20000, 0x100000,
    0x100000, 0x400, 0x400, 0x20, 0x20, 0x100, 0x100, 0x8,
    0x8, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0,
    0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0,
    0x0, 0x0, 0x0,
};
constexpr const char* colourNames[] = {
    "black",
    "blue",
    "red",
    "yellow",
    "white",
    "silver",
    "gold",
    "purple",
    "green",
    "brown",
    "orange",
    "light blue",
    "light green",
    "any",
};
}

int32_t worldSpeechConvertCarTypeToDescription(int32_t carType)
{
    return carType >= 0 && carType < 67 ? carDescriptionCategories[carType] : 0;
}

int32_t worldSpeechConvertCarTypeToUnlockSpeech(int32_t carType)
{
    return carType >= 0 && carType < 67 ? carUnlockCategories[carType] : 0;
}

int32_t worldSpeechConvertTrackNumberToDescription(int32_t trackNumber)
{
    switch (trackNumber) {
    case 11: case 14:
        return 0x1000;
    case 12: case 15:
        return 0x2000;
    case 13: case 16:
        return 0x4000;
    case 21: case 24:
        return 0x8;
    case 22: case 25:
        return 0x10;
    case 23: case 26:
        return 0x20;
    case 31: case 34:
        return 0x200;
    case 32: case 35:
        return 0x400;
    case 33: case 36:
        return 0x800;
    case 41: case 44:
        return 0x4;
    case 42: case 45:
        return 0x2;
    case 43: case 46:
        return 0x1;
    case 61: case 64:
        return 0x40;
    case 62: case 65:
        return 0x80;
    case 63: case 66:
        return 0x100;
    default: return 0;
    }
}

int32_t worldSpeechConvertTrackNumberToUnlockSpeech(int32_t trackNumber)
{
    switch (trackNumber) {
    case 11: case 14:
        return 0x8000;
    case 12: case 15:
        return 0x20;
    case 13: case 16:
        return 0x10000;
    case 21: case 24:
        return 0x8;
    case 22: case 25:
        return 0x10;
    case 23: case 26:
        return 0x800;
    case 31: case 34:
        return 0x1000;
    case 32: case 35:
        return 0x2000;
    case 33: case 36:
        return 0x4000;
    case 41: case 44:
        return 0x100;
    case 42: case 45:
        return 0x2;
    case 43: case 46:
        return 0x20000;
    case 61: case 64:
        return 0x4;
    case 62: case 65:
        return 0x200;
    case 63: case 66:
        return 0x400;
    default: return 0;
    }
}

int32_t worldSpeechConvertColourName(const char* name)
{
    for (uint32_t index = 0; index < sizeof(colourNames) / sizeof(colourNames[0]); ++index)
        if (stringCompareInsensitive(colourNames[index], name) == 0)
            return static_cast<int32_t>(uint32_t{1} << index);
    return 0;
}
