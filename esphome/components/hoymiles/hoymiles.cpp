#include "hoymiles.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <memory>

namespace esphome::hoymiles {

static constexpr ChannelType TYPE_DC = ChannelType::CHANNEL_TYPE_DC;
static constexpr ChannelType TYPE_AC = ChannelType::CHANNEL_TYPE_AC;
static constexpr ChannelType TYPE_INV = ChannelType::CHANNEL_TYPE_INV;

static constexpr ChannelNumber CH0 = ChannelNumber::CHANNEL_NUMBER_CH0;
static constexpr ChannelNumber CH1 = ChannelNumber::CHANNEL_NUMBER_CH1;
static constexpr ChannelNumber CH2 = ChannelNumber::CHANNEL_NUMBER_CH2;
static constexpr ChannelNumber CH3 = ChannelNumber::CHANNEL_NUMBER_CH3;
static constexpr ChannelNumber CH4 = ChannelNumber::CHANNEL_NUMBER_CH4;
static constexpr ChannelNumber CH5 = ChannelNumber::CHANNEL_NUMBER_CH5;

static constexpr uint16_t CH0_NUM = static_cast<uint16_t>(ChannelNumber::CHANNEL_NUMBER_CH0);
static constexpr uint16_t CH1_NUM = static_cast<uint16_t>(ChannelNumber::CHANNEL_NUMBER_CH1);
static constexpr uint16_t CH2_NUM = static_cast<uint16_t>(ChannelNumber::CHANNEL_NUMBER_CH2);
static constexpr uint16_t CH3_NUM = static_cast<uint16_t>(ChannelNumber::CHANNEL_NUMBER_CH3);
static constexpr uint16_t CH4_NUM = static_cast<uint16_t>(ChannelNumber::CHANNEL_NUMBER_CH4);
static constexpr uint16_t CH5_NUM = static_cast<uint16_t>(ChannelNumber::CHANNEL_NUMBER_CH5);

static constexpr FieldId FLD_UDC = FieldId::FIELD_ID_UDC;
static constexpr FieldId FLD_IDC = FieldId::FIELD_ID_IDC;
static constexpr FieldId FLD_PDC = FieldId::FIELD_ID_PDC;
static constexpr FieldId FLD_YD = FieldId::FIELD_ID_YD;
static constexpr FieldId FLD_YT = FieldId::FIELD_ID_YT;
static constexpr FieldId FLD_UAC = FieldId::FIELD_ID_UAC;
static constexpr FieldId FLD_IAC = FieldId::FIELD_ID_IAC;
static constexpr FieldId FLD_PAC = FieldId::FIELD_ID_PAC;
static constexpr FieldId FLD_MPAC = FieldId::FIELD_ID_MPAC;
static constexpr FieldId FLD_F = FieldId::FIELD_ID_F;
static constexpr FieldId FLD_T = FieldId::FIELD_ID_T;
static constexpr FieldId FLD_MT = FieldId::FIELD_ID_MT;
static constexpr FieldId FLD_PF = FieldId::FIELD_ID_PF;
static constexpr FieldId FLD_EFF = FieldId::FIELD_ID_EFF;
static constexpr FieldId FLD_Q = FieldId::FIELD_ID_Q;
static constexpr FieldId FLD_EVT_LOG = FieldId::FIELD_ID_EVT_LOG;
static constexpr FieldId FLD_IRR = FieldId::FIELD_ID_IRR;
static constexpr FieldId FLD_UAC_1N = FieldId::FIELD_ID_UAC_1N;
static constexpr FieldId FLD_UAC_2N = FieldId::FIELD_ID_UAC_2N;
static constexpr FieldId FLD_UAC_3N = FieldId::FIELD_ID_UAC_3N;
static constexpr FieldId FLD_UAC_12 = FieldId::FIELD_ID_UAC_12;
static constexpr FieldId FLD_UAC_23 = FieldId::FIELD_ID_UAC_23;
static constexpr FieldId FLD_UAC_31 = FieldId::FIELD_ID_UAC_31;
static constexpr FieldId FLD_IAC_1 = FieldId::FIELD_ID_IAC_1;
static constexpr FieldId FLD_IAC_2 = FieldId::FIELD_ID_IAC_2;
static constexpr FieldId FLD_IAC_3 = FieldId::FIELD_ID_IAC_3;

static constexpr uint16_t CALC_TOTAL_YT = static_cast<uint16_t>(CalcId::CALC_ID_TOTAL_YT);
static constexpr uint16_t CALC_TOTAL_YD = static_cast<uint16_t>(CalcId::CALC_ID_TOTAL_YD);
static constexpr uint16_t CALC_CH_UDC = static_cast<uint16_t>(CalcId::CALC_ID_CH_UDC);
static constexpr uint16_t CALC_TOTAL_PDC = static_cast<uint16_t>(CalcId::CALC_ID_TOTAL_PDC);
static constexpr uint16_t CALC_TOTAL_EFF = static_cast<uint16_t>(CalcId::CALC_ID_TOTAL_EFF);
static constexpr uint16_t CALC_TOTAL_IAC = static_cast<uint16_t>(CalcId::CALC_ID_TOTAL_IAC);
static constexpr uint16_t CALC_MAX_TEMPERATURE = static_cast<uint16_t>(CalcId::CALC_ID_MAX_TEMPERATURE);
static constexpr uint16_t CALC_MAX_PAC = static_cast<uint16_t>(CalcId::CALC_ID_MAX_PAC);
static constexpr uint16_t CALC_CH_IRR = static_cast<uint16_t>(CalcId::CALC_ID_CH_IRR);

static constexpr uint8_t TX_ART = 9;
static constexpr uint8_t ARD[] = {
    8, 8, 8, 8, 8, 8, 7, 7, 7, 7, 7, 7, 7, 7, 6, 6, 6, 6, 6, 6, 6, 6, 5, 5, 5, 5, 5, 5, 5, 4, 4, 4, 4,
};

static constexpr ByteAssign HM_1CH_ASSIGN[] = {
    {2, 2, 10, TYPE_DC, CH0, FLD_UDC, false},
    {4, 2, 100, TYPE_DC, CH0, FLD_IDC, false},
    {6, 2, 10, TYPE_DC, CH0, FLD_PDC, false},
    {12, 2, 1, TYPE_DC, CH0, FLD_YD, false},
    {8, 4, 1000, TYPE_DC, CH0, FLD_YT, false},
    {CALC_CH_IRR, CH0_NUM, CALC_MARKER, TYPE_DC, CH0, FLD_IRR, false},
    {14, 2, 10, TYPE_AC, CH0, FLD_UAC, false},
    {22, 2, 100, TYPE_AC, CH0, FLD_IAC, false},
    {18, 2, 10, TYPE_AC, CH0, FLD_PAC, false},
    {20, 2, 10, TYPE_AC, CH0, FLD_Q, true},
    {16, 2, 100, TYPE_AC, CH0, FLD_F, false},
    {24, 2, 1000, TYPE_AC, CH0, FLD_PF, false},
    {26, 2, 10, TYPE_INV, CH0, FLD_T, true},
    {28, 2, 1, TYPE_INV, CH0, FLD_EVT_LOG, false},
    {CALC_TOTAL_YD, 0, CALC_MARKER, TYPE_INV, CH0, FLD_YD, false},
    {CALC_TOTAL_YT, 0, CALC_MARKER, TYPE_INV, CH0, FLD_YT, false},
    {CALC_TOTAL_PDC, 0, CALC_MARKER, TYPE_INV, CH0, FLD_PDC, false},
    {CALC_TOTAL_EFF, 0, CALC_MARKER, TYPE_INV, CH0, FLD_EFF, false},
    {CALC_MAX_TEMPERATURE, 0, CALC_MARKER, TYPE_INV, CH0, FLD_MT, true},
    {CALC_MAX_PAC, 0, CALC_MARKER, TYPE_AC, CH0, FLD_MPAC, false},
};
constexpr uint8_t SIZE_HM_1CH = static_cast<uint8_t>(sizeof(HM_1CH_ASSIGN) / sizeof(HM_1CH_ASSIGN[0]));

static constexpr ByteAssign HM_2CH_ASSIGN[] = {
    {2, 2, 10, TYPE_DC, CH0, FLD_UDC, false},
    {4, 2, 100, TYPE_DC, CH0, FLD_IDC, false},
    {6, 2, 10, TYPE_DC, CH0, FLD_PDC, false},
    {22, 2, 1, TYPE_DC, CH0, FLD_YD, false},
    {14, 4, 1000, TYPE_DC, CH0, FLD_YT, false},
    {CALC_CH_IRR, CH0_NUM, CALC_MARKER, TYPE_DC, CH0, FLD_IRR, false},
    {8, 2, 10, TYPE_DC, CH1, FLD_UDC, false},
    {10, 2, 100, TYPE_DC, CH1, FLD_IDC, false},
    {12, 2, 10, TYPE_DC, CH1, FLD_PDC, false},
    {24, 2, 1, TYPE_DC, CH1, FLD_YD, false},
    {18, 4, 1000, TYPE_DC, CH1, FLD_YT, false},
    {CALC_CH_IRR, CH1_NUM, CALC_MARKER, TYPE_DC, CH1, FLD_IRR, false},
    {26, 2, 10, TYPE_AC, CH0, FLD_UAC, false},
    {34, 2, 100, TYPE_AC, CH0, FLD_IAC, false},
    {30, 2, 10, TYPE_AC, CH0, FLD_PAC, false},
    {32, 2, 10, TYPE_AC, CH0, FLD_Q, true},
    {28, 2, 100, TYPE_AC, CH0, FLD_F, false},
    {36, 2, 1000, TYPE_AC, CH0, FLD_PF, false},
    {38, 2, 10, TYPE_INV, CH0, FLD_T, true},
    {40, 2, 1, TYPE_INV, CH0, FLD_EVT_LOG, false},
    {CALC_TOTAL_YD, 0, CALC_MARKER, TYPE_INV, CH0, FLD_YD, false},
    {CALC_TOTAL_YT, 0, CALC_MARKER, TYPE_INV, CH0, FLD_YT, false},
    {CALC_TOTAL_PDC, 0, CALC_MARKER, TYPE_INV, CH0, FLD_PDC, false},
    {CALC_TOTAL_EFF, 0, CALC_MARKER, TYPE_INV, CH0, FLD_EFF, false},
    {CALC_MAX_TEMPERATURE, 0, CALC_MARKER, TYPE_INV, CH0, FLD_MT, true},
    {CALC_MAX_PAC, 0, CALC_MARKER, TYPE_AC, CH0, FLD_MPAC, false},
};
constexpr uint8_t SIZE_HM_2CH = static_cast<uint8_t>(sizeof(HM_2CH_ASSIGN) / sizeof(HM_2CH_ASSIGN[0]));

static constexpr ByteAssign HM_4CH_ASSIGN[] = {
    {2, 2, 10, TYPE_DC, CH0, FLD_UDC, false},
    {4, 2, 100, TYPE_DC, CH0, FLD_IDC, false},
    {8, 2, 10, TYPE_DC, CH0, FLD_PDC, false},
    {20, 2, 1, TYPE_DC, CH0, FLD_YD, false},
    {12, 4, 1000, TYPE_DC, CH0, FLD_YT, false},
    {CALC_CH_IRR, CH0_NUM, CALC_MARKER, TYPE_DC, CH0, FLD_IRR, false},
    {CALC_CH_UDC, CH0_NUM, CALC_MARKER, TYPE_DC, CH1, FLD_UDC, false},
    {6, 2, 100, TYPE_DC, CH1, FLD_IDC, false},
    {10, 2, 10, TYPE_DC, CH1, FLD_PDC, false},
    {22, 2, 1, TYPE_DC, CH1, FLD_YD, false},
    {16, 4, 1000, TYPE_DC, CH1, FLD_YT, false},
    {CALC_CH_IRR, CH1_NUM, CALC_MARKER, TYPE_DC, CH1, FLD_IRR, false},
    {24, 2, 10, TYPE_DC, CH2, FLD_UDC, false},
    {26, 2, 100, TYPE_DC, CH2, FLD_IDC, false},
    {30, 2, 10, TYPE_DC, CH2, FLD_PDC, false},
    {42, 2, 1, TYPE_DC, CH2, FLD_YD, false},
    {34, 4, 1000, TYPE_DC, CH2, FLD_YT, false},
    {CALC_CH_IRR, CH2_NUM, CALC_MARKER, TYPE_DC, CH2, FLD_IRR, false},
    {CALC_CH_UDC, CH2_NUM, CALC_MARKER, TYPE_DC, CH3, FLD_UDC, false},
    {28, 2, 100, TYPE_DC, CH3, FLD_IDC, false},
    {32, 2, 10, TYPE_DC, CH3, FLD_PDC, false},
    {44, 2, 1, TYPE_DC, CH3, FLD_YD, false},
    {38, 4, 1000, TYPE_DC, CH3, FLD_YT, false},
    {CALC_CH_IRR, CH3_NUM, CALC_MARKER, TYPE_DC, CH3, FLD_IRR, false},
    {46, 2, 10, TYPE_AC, CH0, FLD_UAC, false},
    {54, 2, 100, TYPE_AC, CH0, FLD_IAC, false},
    {50, 2, 10, TYPE_AC, CH0, FLD_PAC, false},
    {52, 2, 10, TYPE_AC, CH0, FLD_Q, true},
    {48, 2, 100, TYPE_AC, CH0, FLD_F, false},
    {56, 2, 1000, TYPE_AC, CH0, FLD_PF, false},
    {58, 2, 10, TYPE_INV, CH0, FLD_T, true},
    {60, 2, 1, TYPE_INV, CH0, FLD_EVT_LOG, false},
    {CALC_TOTAL_YD, 0, CALC_MARKER, TYPE_INV, CH0, FLD_YD, false},
    {CALC_TOTAL_YT, 0, CALC_MARKER, TYPE_INV, CH0, FLD_YT, false},
    {CALC_TOTAL_PDC, 0, CALC_MARKER, TYPE_INV, CH0, FLD_PDC, false},
    {CALC_TOTAL_EFF, 0, CALC_MARKER, TYPE_INV, CH0, FLD_EFF, false},
    {CALC_MAX_TEMPERATURE, 0, CALC_MARKER, TYPE_INV, CH0, FLD_MT, true},
    {CALC_MAX_PAC, 0, CALC_MARKER, TYPE_AC, CH0, FLD_MPAC, false},
};
constexpr uint8_t SIZE_HM_4CH = static_cast<uint8_t>(sizeof(HM_4CH_ASSIGN) / sizeof(HM_4CH_ASSIGN[0]));

static constexpr ByteAssign HMS_1CH_ASSIGN[] = {
    {2, 2, 10, TYPE_DC, CH0, FLD_UDC, false},
    {4, 2, 100, TYPE_DC, CH0, FLD_IDC, false},
    {6, 2, 10, TYPE_DC, CH0, FLD_PDC, false},
    {12, 2, 1, TYPE_DC, CH0, FLD_YD, false},
    {8, 4, 1000, TYPE_DC, CH0, FLD_YT, false},
    {CALC_CH_IRR, CH0_NUM, CALC_MARKER, TYPE_DC, CH0, FLD_IRR, false},
    {14, 2, 10, TYPE_AC, CH0, FLD_UAC, false},
    {22, 2, 100, TYPE_AC, CH0, FLD_IAC, false},
    {18, 2, 10, TYPE_AC, CH0, FLD_PAC, false},
    {20, 2, 10, TYPE_AC, CH0, FLD_Q, true},
    {16, 2, 100, TYPE_AC, CH0, FLD_F, false},
    {24, 2, 1000, TYPE_AC, CH0, FLD_PF, false},
    {26, 2, 10, TYPE_INV, CH0, FLD_T, true},
    {28, 2, 1, TYPE_INV, CH0, FLD_EVT_LOG, false},
    {CALC_TOTAL_YD, 0, CALC_MARKER, TYPE_INV, CH0, FLD_YD, false},
    {CALC_TOTAL_YT, 0, CALC_MARKER, TYPE_INV, CH0, FLD_YT, false},
    {CALC_TOTAL_PDC, 0, CALC_MARKER, TYPE_INV, CH0, FLD_PDC, false},
    {CALC_TOTAL_EFF, 0, CALC_MARKER, TYPE_INV, CH0, FLD_EFF, false},
    {CALC_MAX_TEMPERATURE, 0, CALC_MARKER, TYPE_INV, CH0, FLD_MT, true},
    {CALC_MAX_PAC, 0, CALC_MARKER, TYPE_AC, CH0, FLD_MPAC, false},
};
constexpr uint8_t SIZE_HMS_1CH = static_cast<uint8_t>(sizeof(HMS_1CH_ASSIGN) / sizeof(HMS_1CH_ASSIGN[0]));

static constexpr ByteAssign HMS_1CHV2_ASSIGN[] = {
    {2, 2, 10, TYPE_DC, CH0, FLD_UDC, false},
    {6, 2, 100, TYPE_DC, CH0, FLD_IDC, false},
    {10, 2, 10, TYPE_DC, CH0, FLD_PDC, false},
    {22, 2, 1, TYPE_DC, CH0, FLD_YD, false},
    {14, 4, 1000, TYPE_DC, CH0, FLD_YT, false},
    {CALC_CH_IRR, CH0_NUM, CALC_MARKER, TYPE_DC, CH0, FLD_IRR, false},
    {26, 2, 10, TYPE_AC, CH0, FLD_UAC, false},
    {34, 2, 100, TYPE_AC, CH0, FLD_IAC, false},
    {30, 2, 10, TYPE_AC, CH0, FLD_PAC, false},
    {20, 2, 10, TYPE_AC, CH0, FLD_Q, true},
    {28, 2, 100, TYPE_AC, CH0, FLD_F, false},
    {36, 2, 1000, TYPE_AC, CH0, FLD_PF, false},
    {38, 2, 10, TYPE_INV, CH0, FLD_T, true},
    {18, 2, 1, TYPE_INV, CH0, FLD_EVT_LOG, false},
    {CALC_TOTAL_YD, 0, CALC_MARKER, TYPE_INV, CH0, FLD_YD, false},
    {CALC_TOTAL_YT, 0, CALC_MARKER, TYPE_INV, CH0, FLD_YT, false},
    {CALC_TOTAL_PDC, 0, CALC_MARKER, TYPE_INV, CH0, FLD_PDC, false},
    {CALC_TOTAL_EFF, 0, CALC_MARKER, TYPE_INV, CH0, FLD_EFF, false},
    {CALC_MAX_TEMPERATURE, 0, CALC_MARKER, TYPE_INV, CH0, FLD_MT, true},
    {CALC_MAX_PAC, 0, CALC_MARKER, TYPE_AC, CH0, FLD_MPAC, false},
};
constexpr uint8_t SIZE_HMS_1CHV2 = static_cast<uint8_t>(sizeof(HMS_1CHV2_ASSIGN) / sizeof(HMS_1CHV2_ASSIGN[0]));

static constexpr ByteAssign HMS_2CH_ASSIGN[] = {
    {2, 2, 10, TYPE_DC, CH0, FLD_UDC, false},
    {6, 2, 100, TYPE_DC, CH0, FLD_IDC, false},
    {10, 2, 10, TYPE_DC, CH0, FLD_PDC, false},
    {14, 4, 1000, TYPE_DC, CH0, FLD_YT, false},
    {22, 2, 1, TYPE_DC, CH0, FLD_YD, false},
    {CALC_CH_IRR, CH0_NUM, CALC_MARKER, TYPE_DC, CH0, FLD_IRR, false},
    {4, 2, 10, TYPE_DC, CH1, FLD_UDC, false},
    {8, 2, 100, TYPE_DC, CH1, FLD_IDC, false},
    {12, 2, 10, TYPE_DC, CH1, FLD_PDC, false},
    {18, 4, 1000, TYPE_DC, CH1, FLD_YT, false},
    {24, 2, 1, TYPE_DC, CH1, FLD_YD, false},
    {CALC_CH_IRR, CH1_NUM, CALC_MARKER, TYPE_DC, CH1, FLD_IRR, false},
    {26, 2, 10, TYPE_AC, CH0, FLD_UAC, false},
    {34, 2, 100, TYPE_AC, CH0, FLD_IAC, false},
    {30, 2, 10, TYPE_AC, CH0, FLD_PAC, false},
    {32, 2, 10, TYPE_AC, CH0, FLD_Q, true},
    {28, 2, 100, TYPE_AC, CH0, FLD_F, false},
    {36, 2, 1000, TYPE_AC, CH0, FLD_PF, false},
    {38, 2, 10, TYPE_INV, CH0, FLD_T, true},
    {40, 2, 1, TYPE_INV, CH0, FLD_EVT_LOG, false},
    {CALC_TOTAL_YD, 0, CALC_MARKER, TYPE_INV, CH0, FLD_YD, false},
    {CALC_TOTAL_YT, 0, CALC_MARKER, TYPE_INV, CH0, FLD_YT, false},
    {CALC_TOTAL_PDC, 0, CALC_MARKER, TYPE_INV, CH0, FLD_PDC, false},
    {CALC_TOTAL_EFF, 0, CALC_MARKER, TYPE_INV, CH0, FLD_EFF, false},
    {CALC_MAX_TEMPERATURE, 0, CALC_MARKER, TYPE_INV, CH0, FLD_MT, true},
    {CALC_MAX_PAC, 0, CALC_MARKER, TYPE_AC, CH0, FLD_MPAC, false},
};
constexpr uint8_t SIZE_HMS_2CH = static_cast<uint8_t>(sizeof(HMS_2CH_ASSIGN) / sizeof(HMS_2CH_ASSIGN[0]));

static constexpr ByteAssign HMS_4CH_ASSIGN[] = {
    {2, 2, 10, TYPE_DC, CH0, FLD_UDC, false},
    {6, 2, 100, TYPE_DC, CH0, FLD_IDC, false},
    {10, 2, 10, TYPE_DC, CH0, FLD_PDC, false},
    {22, 2, 1, TYPE_DC, CH0, FLD_YD, false},
    {14, 4, 1000, TYPE_DC, CH0, FLD_YT, false},
    {CALC_CH_IRR, CH0_NUM, CALC_MARKER, TYPE_DC, CH0, FLD_IRR, false},
    {4, 2, 10, TYPE_DC, CH1, FLD_UDC, false},
    {8, 2, 100, TYPE_DC, CH1, FLD_IDC, false},
    {12, 2, 10, TYPE_DC, CH1, FLD_PDC, false},
    {24, 2, 1, TYPE_DC, CH1, FLD_YD, false},
    {18, 4, 1000, TYPE_DC, CH1, FLD_YT, false},
    {CALC_CH_IRR, CH1_NUM, CALC_MARKER, TYPE_DC, CH1, FLD_IRR, false},
    {26, 2, 10, TYPE_DC, CH2, FLD_UDC, false},
    {30, 2, 100, TYPE_DC, CH2, FLD_IDC, false},
    {34, 2, 10, TYPE_DC, CH2, FLD_PDC, false},
    {46, 2, 1, TYPE_DC, CH2, FLD_YD, false},
    {38, 4, 1000, TYPE_DC, CH2, FLD_YT, false},
    {CALC_CH_IRR, CH2_NUM, CALC_MARKER, TYPE_DC, CH2, FLD_IRR, false},
    {28, 2, 10, TYPE_DC, CH3, FLD_UDC, false},
    {32, 2, 100, TYPE_DC, CH3, FLD_IDC, false},
    {36, 2, 10, TYPE_DC, CH3, FLD_PDC, false},
    {48, 2, 1, TYPE_DC, CH3, FLD_YD, false},
    {42, 4, 1000, TYPE_DC, CH3, FLD_YT, false},
    {CALC_CH_IRR, CH3_NUM, CALC_MARKER, TYPE_DC, CH3, FLD_IRR, false},
    {50, 2, 10, TYPE_AC, CH0, FLD_UAC, false},
    {58, 2, 100, TYPE_AC, CH0, FLD_IAC, false},
    {54, 2, 10, TYPE_AC, CH0, FLD_PAC, false},
    {56, 2, 10, TYPE_AC, CH0, FLD_Q, true},
    {52, 2, 100, TYPE_AC, CH0, FLD_F, false},
    {60, 2, 1000, TYPE_AC, CH0, FLD_PF, false},
    {62, 2, 10, TYPE_INV, CH0, FLD_T, true},
    {64, 2, 1, TYPE_INV, CH0, FLD_EVT_LOG, false},
    {CALC_TOTAL_YD, 0, CALC_MARKER, TYPE_INV, CH0, FLD_YD, false},
    {CALC_TOTAL_YT, 0, CALC_MARKER, TYPE_INV, CH0, FLD_YT, false},
    {CALC_TOTAL_PDC, 0, CALC_MARKER, TYPE_INV, CH0, FLD_PDC, false},
    {CALC_TOTAL_EFF, 0, CALC_MARKER, TYPE_INV, CH0, FLD_EFF, false},
    {CALC_MAX_TEMPERATURE, 0, CALC_MARKER, TYPE_INV, CH0, FLD_MT, true},
    {CALC_MAX_PAC, 0, CALC_MARKER, TYPE_AC, CH0, FLD_MPAC, false},
};
constexpr uint8_t SIZE_HMS_4CH = static_cast<uint8_t>(sizeof(HMS_4CH_ASSIGN) / sizeof(HMS_4CH_ASSIGN[0]));

static constexpr ByteAssign HERF_1CH_ASSIGN[] = {
    {2, 2, 10, TYPE_DC, CH0, FLD_UDC, false},
    {6, 2, 100, TYPE_DC, CH0, FLD_IDC, false},
    {10, 2, 10, TYPE_DC, CH0, FLD_PDC, false},
    {22, 2, 1, TYPE_DC, CH0, FLD_YD, false},
    {14, 4, 1000, TYPE_DC, CH0, FLD_YT, false},
    {CALC_CH_IRR, CH0_NUM, CALC_MARKER, TYPE_DC, CH0, FLD_IRR, false},
    {26, 2, 10, TYPE_AC, CH0, FLD_UAC, false},
    {34, 2, 100, TYPE_AC, CH0, FLD_IAC, false},
    {30, 2, 10, TYPE_AC, CH0, FLD_PAC, false},
    {40, 2, 10, TYPE_AC, CH0, FLD_Q, true},
    {28, 2, 100, TYPE_AC, CH0, FLD_F, false},
    {36, 2, 1000, TYPE_AC, CH0, FLD_PF, false},
    {38, 2, 10, TYPE_INV, CH0, FLD_T, true},
    {40, 2, 1, TYPE_INV, CH0, FLD_EVT_LOG, false},
    {CALC_TOTAL_YD, 0, CALC_MARKER, TYPE_INV, CH0, FLD_YD, false},
    {CALC_TOTAL_YT, 0, CALC_MARKER, TYPE_INV, CH0, FLD_YT, false},
    {CALC_TOTAL_PDC, 0, CALC_MARKER, TYPE_INV, CH0, FLD_PDC, false},
    {CALC_TOTAL_EFF, 0, CALC_MARKER, TYPE_INV, CH0, FLD_EFF, false},
    {CALC_MAX_TEMPERATURE, 0, CALC_MARKER, TYPE_INV, CH0, FLD_MT, true},
    {CALC_MAX_PAC, 0, CALC_MARKER, TYPE_AC, CH0, FLD_MPAC, false},
};
constexpr uint8_t SIZE_HERF_1CH = static_cast<uint8_t>(sizeof(HERF_1CH_ASSIGN) / sizeof(HERF_1CH_ASSIGN[0]));

static constexpr ByteAssign HERF_2CH_ASSIGN[] = {
    {2, 2, 10, TYPE_DC, CH0, FLD_UDC, false},
    {6, 2, 100, TYPE_DC, CH0, FLD_IDC, false},
    {10, 2, 10, TYPE_DC, CH0, FLD_PDC, false},
    {22, 2, 1, TYPE_DC, CH0, FLD_YD, false},
    {14, 4, 1000, TYPE_DC, CH0, FLD_YT, false},
    {CALC_CH_IRR, CH0_NUM, CALC_MARKER, TYPE_DC, CH0, FLD_IRR, false},
    {4, 2, 10, TYPE_DC, CH1, FLD_UDC, false},
    {8, 2, 100, TYPE_DC, CH1, FLD_IDC, false},
    {12, 2, 10, TYPE_DC, CH1, FLD_PDC, false},
    {24, 2, 1, TYPE_DC, CH1, FLD_YD, false},
    {18, 4, 1000, TYPE_DC, CH1, FLD_YT, false},
    {CALC_CH_IRR, CH1_NUM, CALC_MARKER, TYPE_DC, CH1, FLD_IRR, false},
    {26, 2, 10, TYPE_AC, CH0, FLD_UAC, false},
    {34, 2, 100, TYPE_AC, CH0, FLD_IAC, false},
    {30, 2, 10, TYPE_AC, CH0, FLD_PAC, false},
    {32, 2, 10, TYPE_AC, CH0, FLD_Q, true},
    {28, 2, 100, TYPE_AC, CH0, FLD_F, false},
    {36, 2, 1000, TYPE_AC, CH0, FLD_PF, false},
    {38, 2, 10, TYPE_INV, CH0, FLD_T, true},
    {40, 2, 1, TYPE_INV, CH0, FLD_EVT_LOG, false},
    {CALC_TOTAL_YD, 0, CALC_MARKER, TYPE_INV, CH0, FLD_YD, false},
    {CALC_TOTAL_YT, 0, CALC_MARKER, TYPE_INV, CH0, FLD_YT, false},
    {CALC_TOTAL_PDC, 0, CALC_MARKER, TYPE_INV, CH0, FLD_PDC, false},
    {CALC_TOTAL_EFF, 0, CALC_MARKER, TYPE_INV, CH0, FLD_EFF, false},
    {CALC_MAX_TEMPERATURE, 0, CALC_MARKER, TYPE_INV, CH0, FLD_MT, true},
    {CALC_MAX_PAC, 0, CALC_MARKER, TYPE_AC, CH0, FLD_MPAC, false},
};
constexpr uint8_t SIZE_HERF_2CH = static_cast<uint8_t>(sizeof(HERF_2CH_ASSIGN) / sizeof(HERF_2CH_ASSIGN[0]));

static constexpr ByteAssign HMT_4CH_ASSIGN[] = {
    {2, 2, 10, TYPE_DC, CH0, FLD_UDC, false},
    {4, 2, 100, TYPE_DC, CH0, FLD_IDC, false},
    {8, 2, 10, TYPE_DC, CH0, FLD_PDC, false},
    {12, 4, 1000, TYPE_DC, CH0, FLD_YT, false},
    {20, 2, 1, TYPE_DC, CH0, FLD_YD, false},
    {CALC_CH_IRR, CH0_NUM, CALC_MARKER, TYPE_DC, CH0, FLD_IRR, false},
    {2, 2, 10, TYPE_DC, CH1, FLD_UDC, false},
    {6, 2, 100, TYPE_DC, CH1, FLD_IDC, false},
    {10, 2, 10, TYPE_DC, CH1, FLD_PDC, false},
    {16, 4, 1000, TYPE_DC, CH1, FLD_YT, false},
    {22, 2, 1, TYPE_DC, CH1, FLD_YD, false},
    {CALC_CH_IRR, CH1_NUM, CALC_MARKER, TYPE_DC, CH1, FLD_IRR, false},
    {24, 2, 10, TYPE_DC, CH2, FLD_UDC, false},
    {26, 2, 100, TYPE_DC, CH2, FLD_IDC, false},
    {30, 2, 10, TYPE_DC, CH2, FLD_PDC, false},
    {34, 4, 1000, TYPE_DC, CH2, FLD_YT, false},
    {42, 2, 1, TYPE_DC, CH2, FLD_YD, false},
    {CALC_CH_IRR, CH2_NUM, CALC_MARKER, TYPE_DC, CH2, FLD_IRR, false},
    {24, 2, 10, TYPE_DC, CH3, FLD_UDC, false},
    {28, 2, 100, TYPE_DC, CH3, FLD_IDC, false},
    {32, 2, 10, TYPE_DC, CH3, FLD_PDC, false},
    {38, 4, 1000, TYPE_DC, CH3, FLD_YT, false},
    {44, 2, 1, TYPE_DC, CH3, FLD_YD, false},
    {CALC_CH_IRR, CH3_NUM, CALC_MARKER, TYPE_DC, CH3, FLD_IRR, false},
    {74, 2, 10, TYPE_AC, CH0, FLD_UAC, false},
    {68, 2, 10, TYPE_AC, CH0, FLD_UAC_1N, false},
    {70, 2, 10, TYPE_AC, CH0, FLD_UAC_2N, false},
    {72, 2, 10, TYPE_AC, CH0, FLD_UAC_3N, false},
    {74, 2, 10, TYPE_AC, CH0, FLD_UAC_12, false},
    {76, 2, 10, TYPE_AC, CH0, FLD_UAC_23, false},
    {78, 2, 10, TYPE_AC, CH0, FLD_UAC_31, false},
    {80, 2, 100, TYPE_AC, CH0, FLD_F, false},
    {82, 2, 10, TYPE_AC, CH0, FLD_PAC, false},
    {84, 2, 10, TYPE_AC, CH0, FLD_Q, true},
    {86, 2, 100, TYPE_AC, CH0, FLD_IAC, false},
    {86, 2, 100, TYPE_AC, CH0, FLD_IAC_1, false},
    {88, 2, 100, TYPE_AC, CH0, FLD_IAC_2, false},
    {90, 2, 100, TYPE_AC, CH0, FLD_IAC_3, false},
    {92, 2, 1000, TYPE_AC, CH0, FLD_PF, false},
    {94, 2, 10, TYPE_INV, CH0, FLD_T, true},
    {96, 2, 1, TYPE_INV, CH0, FLD_EVT_LOG, false},
    {CALC_TOTAL_YD, 0, CALC_MARKER, TYPE_INV, CH0, FLD_YD, false},
    {CALC_TOTAL_YT, 0, CALC_MARKER, TYPE_INV, CH0, FLD_YT, false},
    {CALC_TOTAL_PDC, 0, CALC_MARKER, TYPE_INV, CH0, FLD_PDC, false},
    {CALC_TOTAL_EFF, 0, CALC_MARKER, TYPE_INV, CH0, FLD_EFF, false},
    {CALC_MAX_TEMPERATURE, 0, CALC_MARKER, TYPE_INV, CH0, FLD_MT, true},
    {CALC_MAX_PAC, 0, CALC_MARKER, TYPE_AC, CH0, FLD_MPAC, false},
};
constexpr uint8_t SIZE_HMT_4CH = static_cast<uint8_t>(sizeof(HMT_4CH_ASSIGN) / sizeof(HMT_4CH_ASSIGN[0]));

static constexpr ByteAssign HMT_6CH_ASSIGN[] = {
    {2, 2, 10, TYPE_DC, CH0, FLD_UDC, false},
    {4, 2, 100, TYPE_DC, CH0, FLD_IDC, false},
    {8, 2, 10, TYPE_DC, CH0, FLD_PDC, false},
    {12, 4, 1000, TYPE_DC, CH0, FLD_YT, false},
    {20, 2, 1, TYPE_DC, CH0, FLD_YD, false},
    {CALC_CH_IRR, CH0_NUM, CALC_MARKER, TYPE_DC, CH0, FLD_IRR, false},
    {2, 2, 10, TYPE_DC, CH1, FLD_UDC, false},
    {6, 2, 100, TYPE_DC, CH1, FLD_IDC, false},
    {10, 2, 10, TYPE_DC, CH1, FLD_PDC, false},
    {16, 4, 1000, TYPE_DC, CH1, FLD_YT, false},
    {22, 2, 1, TYPE_DC, CH1, FLD_YD, false},
    {CALC_CH_IRR, CH1_NUM, CALC_MARKER, TYPE_DC, CH1, FLD_IRR, false},
    {24, 2, 10, TYPE_DC, CH2, FLD_UDC, false},
    {26, 2, 100, TYPE_DC, CH2, FLD_IDC, false},
    {30, 2, 10, TYPE_DC, CH2, FLD_PDC, false},
    {34, 4, 1000, TYPE_DC, CH2, FLD_YT, false},
    {42, 2, 1, TYPE_DC, CH2, FLD_YD, false},
    {CALC_CH_IRR, CH2_NUM, CALC_MARKER, TYPE_DC, CH2, FLD_IRR, false},
    {24, 2, 10, TYPE_DC, CH3, FLD_UDC, false},
    {28, 2, 100, TYPE_DC, CH3, FLD_IDC, false},
    {32, 2, 10, TYPE_DC, CH3, FLD_PDC, false},
    {38, 4, 1000, TYPE_DC, CH3, FLD_YT, false},
    {44, 2, 1, TYPE_DC, CH3, FLD_YD, false},
    {CALC_CH_IRR, CH3_NUM, CALC_MARKER, TYPE_DC, CH3, FLD_IRR, false},
    {46, 2, 10, TYPE_DC, CH4, FLD_UDC, false},
    {48, 2, 100, TYPE_DC, CH4, FLD_IDC, false},
    {52, 2, 10, TYPE_DC, CH4, FLD_PDC, false},
    {56, 4, 1000, TYPE_DC, CH4, FLD_YT, false},
    {64, 2, 1, TYPE_DC, CH4, FLD_YD, false},
    {CALC_CH_IRR, CH4_NUM, CALC_MARKER, TYPE_DC, CH4, FLD_IRR, false},
    {46, 2, 10, TYPE_DC, CH5, FLD_UDC, false},
    {50, 2, 100, TYPE_DC, CH5, FLD_IDC, false},
    {54, 2, 10, TYPE_DC, CH5, FLD_PDC, false},
    {60, 4, 1000, TYPE_DC, CH5, FLD_YT, false},
    {66, 2, 1, TYPE_DC, CH5, FLD_YD, false},
    {CALC_CH_IRR, CH5_NUM, CALC_MARKER, TYPE_DC, CH5, FLD_IRR, false},
    {74, 2, 10, TYPE_AC, CH0, FLD_UAC, false},
    {68, 2, 10, TYPE_AC, CH0, FLD_UAC_1N, false},
    {70, 2, 10, TYPE_AC, CH0, FLD_UAC_2N, false},
    {72, 2, 10, TYPE_AC, CH0, FLD_UAC_3N, false},
    {74, 2, 10, TYPE_AC, CH0, FLD_UAC_12, false},
    {76, 2, 10, TYPE_AC, CH0, FLD_UAC_23, false},
    {78, 2, 10, TYPE_AC, CH0, FLD_UAC_31, false},
    {80, 2, 100, TYPE_AC, CH0, FLD_F, false},
    {82, 2, 10, TYPE_AC, CH0, FLD_PAC, false},
    {84, 2, 10, TYPE_AC, CH0, FLD_Q, true},
    {CALC_TOTAL_IAC, 0, CALC_MARKER, TYPE_AC, CH0, FLD_IAC, false},
    {86, 2, 100, TYPE_AC, CH0, FLD_IAC_1, false},
    {88, 2, 100, TYPE_AC, CH0, FLD_IAC_2, false},
    {90, 2, 100, TYPE_AC, CH0, FLD_IAC_3, false},
    {92, 2, 1000, TYPE_AC, CH0, FLD_PF, false},
    {94, 2, 10, TYPE_INV, CH0, FLD_T, true},
    {96, 2, 1, TYPE_INV, CH0, FLD_EVT_LOG, false},
    {CALC_TOTAL_YD, 0, CALC_MARKER, TYPE_INV, CH0, FLD_YD, false},
    {CALC_TOTAL_YT, 0, CALC_MARKER, TYPE_INV, CH0, FLD_YT, false},
    {CALC_TOTAL_PDC, 0, CALC_MARKER, TYPE_INV, CH0, FLD_PDC, false},
    {CALC_TOTAL_EFF, 0, CALC_MARKER, TYPE_INV, CH0, FLD_EFF, false},
    {CALC_MAX_TEMPERATURE, 0, CALC_MARKER, TYPE_INV, CH0, FLD_MT, true},
    {CALC_MAX_PAC, 0, CALC_MARKER, TYPE_AC, CH0, FLD_MPAC, false},
};
constexpr uint8_t SIZE_HMT_6CH = static_cast<uint8_t>(sizeof(HMT_6CH_ASSIGN) / sizeof(HMT_6CH_ASSIGN[0]));

static const ByteAssign *find_assignment(const ByteAssign *table, uint8_t size, ChannelType type, ChannelNumber ch,
                                         FieldId field) {
  for (uint8_t i = 0; i < size; ++i) {
    if (table[i].type == type && table[i].ch == ch && table[i].field == field) {
      return &table[i];
    }
  }
  return nullptr;
}

static bool check_fragment_crc(const uint8_t *fragment, uint8_t len) {
  if (len == 0 || len > MAX_RF_PAYLOAD_SIZE) {
    return false;
  }
  const uint8_t crc = crc8(fragment, len - 1, 0x00, 0x01, true);
  return crc == fragment[len - 1];
}

static void radio_address_array(uint8_t address[5], uint64_t radio_id) {
  address[0] = static_cast<uint8_t>(radio_id & 0xff);
  address[1] = static_cast<uint8_t>((radio_id >> 8) & 0xff);
  address[2] = static_cast<uint8_t>((radio_id >> 16) & 0xff);
  address[3] = static_cast<uint8_t>((radio_id >> 24) & 0xff);
  address[4] = static_cast<uint8_t>((radio_id >> 32) & 0xff);
}

void HoymilesStats::assign_model_() {
  this->assignment_ = nullptr;
  this->assignment_size_ = 0;
  this->dc_channel_count_ = 0;

  switch (this->model_) {
    case MODEL_HM_1CH:
      this->assignment_ = &HM_1CH_ASSIGN[0];
      this->assignment_size_ = SIZE_HM_1CH;
      this->dc_channel_count_ = 1;
      break;
    case MODEL_HM_2CH:
      this->assignment_ = &HM_2CH_ASSIGN[0];
      this->assignment_size_ = SIZE_HM_2CH;
      this->dc_channel_count_ = 2;
      break;
    case MODEL_HM_4CH:
      this->assignment_ = &HM_4CH_ASSIGN[0];
      this->assignment_size_ = SIZE_HM_4CH;
      this->dc_channel_count_ = 4;
      break;
    case MODEL_HMS_1CH:
      this->assignment_ = &HMS_1CH_ASSIGN[0];
      this->assignment_size_ = SIZE_HMS_1CH;
      this->dc_channel_count_ = 1;
      break;
    case MODEL_HMS_1CH_V2:
      this->assignment_ = &HMS_1CHV2_ASSIGN[0];
      this->assignment_size_ = SIZE_HMS_1CHV2;
      this->dc_channel_count_ = 1;
      break;
    case MODEL_HMS_2CH:
      this->assignment_ = &HMS_2CH_ASSIGN[0];
      this->assignment_size_ = SIZE_HMS_2CH;
      this->dc_channel_count_ = 2;
      break;
    case MODEL_HMS_4CH:
      this->assignment_ = &HMS_4CH_ASSIGN[0];
      this->assignment_size_ = SIZE_HMS_4CH;
      this->dc_channel_count_ = 4;
      break;
    case MODEL_HERF_1CH:
      this->assignment_ = &HERF_1CH_ASSIGN[0];
      this->assignment_size_ = SIZE_HERF_1CH;
      this->dc_channel_count_ = 1;
      break;
    case MODEL_HERF_2CH:
      this->assignment_ = &HERF_2CH_ASSIGN[0];
      this->assignment_size_ = SIZE_HERF_2CH;
      this->dc_channel_count_ = 2;
      break;
    case MODEL_HERF_4CH:
      this->assignment_ = &HM_4CH_ASSIGN[0];
      this->assignment_size_ = SIZE_HM_4CH;
      this->dc_channel_count_ = 4;
      break;
    case MODEL_HMT_4CH:
      this->assignment_ = &HMT_4CH_ASSIGN[0];
      this->assignment_size_ = SIZE_HMT_4CH;
      this->dc_channel_count_ = 4;
      break;
    case MODEL_HMT_6CH:
      this->assignment_ = &HMT_6CH_ASSIGN[0];
      this->assignment_size_ = SIZE_HMT_6CH;
      this->dc_channel_count_ = 6;
      break;
    default:
      break;
  }

  this->expected_stats_size_ = 0;
  for (uint8_t i = 0; i < this->assignment_size_; ++i) {
    const ByteAssign &entry = this->assignment_[i];
    if (entry.div == CALC_MARKER) {
      continue;
    }
    const uint16_t end = entry.start + entry.num;
    if (end > this->expected_stats_size_) {
      this->expected_stats_size_ = static_cast<uint8_t>(end);
    }
  }
}

HoymilesStats::HoymilesStats(uint64_t serial, uint8_t model, uint8_t spi_host)
    : serial_{serial}, model_{model}, spi_host_{spi_host} {}

void HoymilesStats::setup() {
  this->assign_model_();
  if (this->assignment_ == nullptr) {
    this->mark_failed();
    return;
  }
#if defined(USE_ARDUINO) && defined(USE_ESP32) && defined(USE_HOYMILES_RF24)
  if (!this->radio_ok_ && !this->init_radio_()) {
    this->mark_failed(LOG_STR("NRF not connected"));
    return;
  }
  if (this->irq_pin_ != nullptr) {
    this->irq_pin_->attach_interrupt(&HoymilesStats::intr, this, gpio::INTERRUPT_FALLING_EDGE);
  }
#endif
}

void HoymilesStats::update() {
#if defined(USE_ARDUINO) && defined(USE_ESP32) && defined(USE_HOYMILES_RF24)
  if (!this->radio_ok_ || this->busy_) {
    return;
  }
  // The inverter sets its own clock from the timestamp in the request, so asking it before
  // this device has a synced clock would reset the inverter to 1970 and spoil its day counts.
  if (!this->time_->now().is_valid()) {
    this->status_set_warning(LOG_STR("Clock not set"));
    return;
  }
  this->status_clear_warning();
  this->request_stats_(this->time_->timestamp_now());
#endif
}

void HoymilesStats::loop() {
  if (this->is_failed()) {
    return;
  }
#if defined(USE_ARDUINO) && defined(USE_ESP32) && defined(USE_HOYMILES_RF24)
  PollingComponent::loop();
  if (this->radio_ok_) {
    if (this->irq_pin_ == nullptr || this->packet_received_) {
      this->process_radio_packets_();
      this->packet_received_ = false;
    }
    this->switch_rx_channel_(false);
    const uint32_t now = App.get_loop_component_start_time();
    if (this->busy_ && static_cast<int32_t>(now - this->busy_until_ms_) >= 0) {
      this->handle_timeout_();
    }
  }
#endif
}

void HoymilesStats::dump_config() {
  ESP_LOGCONFIG(TAG, "Hoymiles Stats");
  ESP_LOGI(TAG, "Serial: %" PRIx64, this->serial_);
  ESP_LOGI(TAG, "DTU: %" PRIx64, this->dtu_serial_);
  ESP_LOGI(TAG, "CE pin: %u", this->ce_pin_);
  if (this->irq_pin_ != nullptr) {
    LOG_PIN("IRQ pin: ", this->irq_pin_);
  }
}

uint64_t HoymilesStats::convert_serial_to_radio_id_(uint64_t serial) const {
  uint64_t id = 0x01;
  id |= static_cast<uint64_t>((serial >> 24) & 0xff) << 8;
  id |= static_cast<uint64_t>((serial >> 16) & 0xff) << 16;
  id |= static_cast<uint64_t>((serial >> 8) & 0xff) << 24;
  id |= static_cast<uint64_t>(serial & 0xff) << 32;
  return id;
}

void HoymilesStats::convert_serial_to_packet_id_(uint8_t buffer[4], uint64_t serial) const {
  buffer[0] = static_cast<uint8_t>((serial >> 24) & 0xff);
  buffer[1] = static_cast<uint8_t>((serial >> 16) & 0xff);
  buffer[2] = static_cast<uint8_t>((serial >> 8) & 0xff);
  buffer[3] = static_cast<uint8_t>(serial & 0xff);
}

void HoymilesStats::reset_fragments_() {
  this->fragment_last_id_ = 0;
  this->fragment_max_id_ = 0;
  this->retransmit_count_ = 0;
  for (Fragment &fragment : this->fragments_) {
    fragment.received = false;
    fragment.len = 0;
    fragment.main_cmd = 0;
  }
}

void HoymilesStats::add_rx_fragment_(const uint8_t *fragment, uint8_t len) {
  if (len < 11 || (len - 11) > MAX_RF_PAYLOAD_SIZE) {
    return;
  }
  const uint8_t code = fragment[9];
  const uint8_t id = code & 0x7f;
  if (id == 0 || id >= MAX_RF_FRAGMENT_COUNT) {
    return;
  }
  Fragment &slot = this->fragments_[id - 1];
  slot.len = len - 11;
  std::memcpy(slot.data.data(), fragment + 10, slot.len);
  slot.main_cmd = fragment[0];
  slot.received = true;
  if (id > this->fragment_last_id_) {
    this->fragment_last_id_ = id;
  }
  if ((code & 0x80) != 0) {
    this->fragment_max_id_ = id;
  }
}

bool HoymilesStats::verify_response_() {
  if (this->fragment_max_id_ == 0) {
    return false;
  }
  uint16_t crc = 0xffff;
  uint16_t received_crc = 0;
  for (uint8_t i = 0; i < this->fragment_max_id_; ++i) {
    const Fragment &f = this->fragments_[i];
    if (!f.received || f.main_cmd != STATS_RESPONSE_CMD || f.len < 2) {
      return false;
    }
    if (i + 1 == this->fragment_max_id_) {
      crc = crc16(f.data.data(), static_cast<uint16_t>(f.len - 2), crc, 0xa001);
      received_crc = (static_cast<uint16_t>(f.data[f.len - 2]) << 8) | f.data[f.len - 1];
    } else {
      crc = crc16(f.data.data(), f.len, crc, 0xa001);
    }
  }
  return crc == received_crc;
}

bool HoymilesStats::store_response_() {
  if (this->fragment_max_id_ == 0) {
    return false;
  }
  uint8_t offset = 0;
  for (uint8_t i = 0; i < this->fragment_max_id_; ++i) {
    const Fragment &f = this->fragments_[i];
    if (!f.received || f.len == 0) {
      return false;
    }
    if (offset + f.len > STATISTIC_PACKET_SIZE) {
      return false;
    }
    std::memcpy(this->stats_buffer_.data() + offset, f.data.data(), f.len);
    offset += f.len;
  }
  this->stats_size_ = offset;
  return offset >= this->expected_stats_size_;
}

bool HoymilesStats::is_complete_transaction_() const {
  if (this->fragment_max_id_ == 0) {
    return false;
  }
  for (uint8_t i = 0; i < this->fragment_max_id_; ++i) {
    if (!this->fragments_[i].received) {
      return false;
    }
  }
  return true;
}

void HoymilesStats::handle_timeout_() {
  if (this->fragment_last_id_ == 0) {
    if (this->resend_count_++ < MAX_RESEND_COUNT) {
      this->request_stats_(this->time_->timestamp_now());
      return;
    }
    this->resend_count_ = 0;
    this->busy_ = false;
    this->reset_fragments_();
    this->status_set_warning(LOG_STR("No response"));
    return;
  }

  if (this->fragment_max_id_ == 0) {
    const uint8_t frame = this->fragment_last_id_ + 1;
    if (frame < MAX_RF_FRAGMENT_COUNT && this->retransmit_count_++ < MAX_RETRANSMIT_COUNT) {
      this->request_frame_(frame);
      return;
    }
    this->busy_ = false;
    this->retransmit_count_ = 0;
    this->reset_fragments_();
    this->status_set_warning(LOG_STR("Last fragment missing"));
    return;
  }

  for (uint8_t i = 0; i + 1 < this->fragment_max_id_; ++i) {
    if (!this->fragments_[i].received) {
      if (this->retransmit_count_++ < MAX_RETRANSMIT_COUNT) {
        this->request_frame_(i + 1);
      } else {
        this->busy_ = false;
        this->retransmit_count_ = 0;
        this->reset_fragments_();
        this->status_set_warning(LOG_STR("Middle fragment missing"));
      }
      return;
    }
  }

  const bool ok = this->verify_response_() && this->store_response_();
  this->stats_valid_ = ok;
  if (ok) {
    this->publish_sensors_();
    this->status_clear_warning();
  } else {
    this->status_set_warning(LOG_STR("Bad response CRC"));
  }

  this->busy_ = false;
  this->resend_count_ = 0;
  this->retransmit_count_ = 0;
  this->reset_fragments_();
}

float HoymilesStats::get_channel_field_(ChannelType type, uint8_t channel, FieldId field) {
  if (this->assignment_ == nullptr || !this->stats_valid_) {
    return 0.0f;
  }
  const ChannelNumber ch = static_cast<ChannelNumber>(channel);
  const ByteAssign *entry = find_assignment(this->assignment_, this->assignment_size_, type, ch, field);
  if (entry == nullptr) {
    return 0.0f;
  }
  if (entry->div == CALC_MARKER) {
    return this->calculate_(static_cast<uint8_t>(entry->start), static_cast<uint8_t>(entry->num));
  }
  const uint16_t end = entry->start + entry->num;
  if (end > this->stats_size_) {
    return 0.0f;
  }
  uint32_t value = 0;
  for (uint16_t i = 0; i < entry->num; ++i) {
    value = (value << 8) | this->stats_buffer_[entry->start + i];
  }
  float result = 0.0f;
  if (entry->is_signed && entry->num == 2) {
    result = static_cast<float>(static_cast<int16_t>(value));
  } else if (entry->is_signed && entry->num == 4) {
    result = static_cast<float>(static_cast<int32_t>(value));
  } else {
    result = static_cast<float>(value);
  }
  if (entry->div == 0) {
    return 0.0f;
  }
  return result / static_cast<float>(entry->div);
}

float HoymilesStats::calculate_(uint8_t calc_id, uint8_t arg) {
  switch (calc_id) {
    case static_cast<uint8_t>(CalcId::CALC_ID_TOTAL_YT): {
      float total = 0.0f;
      for (uint8_t i = 0; i < this->dc_channel_count_; ++i) {
        total += this->get_channel_field_(TYPE_DC, i, FLD_YT);
      }
      return total;
    }
    case static_cast<uint8_t>(CalcId::CALC_ID_TOTAL_YD): {
      float total = 0.0f;
      for (uint8_t i = 0; i < this->dc_channel_count_; ++i) {
        total += this->get_channel_field_(TYPE_DC, i, FLD_YD);
      }
      return total;
    }
    case static_cast<uint8_t>(CalcId::CALC_ID_CH_UDC):
      return this->get_channel_field_(TYPE_DC, arg, FLD_UDC);
    case static_cast<uint8_t>(CalcId::CALC_ID_TOTAL_PDC): {
      float total = 0.0f;
      for (uint8_t i = 0; i < this->dc_channel_count_; ++i) {
        total += this->get_channel_field_(TYPE_DC, i, FLD_PDC);
      }
      return total;
    }
    case static_cast<uint8_t>(CalcId::CALC_ID_TOTAL_EFF): {
      float ac_power = 0.0f;
      for (uint8_t i = 0; i < 1; ++i) {
        ac_power += this->get_channel_field_(TYPE_AC, i, FLD_PAC);
      }
      float dc_power = 0.0f;
      for (uint8_t i = 0; i < this->dc_channel_count_; ++i) {
        dc_power += this->get_channel_field_(TYPE_DC, i, FLD_PDC);
      }
      if (dc_power > 0.0f) {
        return ac_power / dc_power * 100.0f;
      }
      return 0.0f;
    }
    case static_cast<uint8_t>(CalcId::CALC_ID_TOTAL_IAC):
      return this->get_channel_field_(TYPE_AC, 0, FLD_IAC_1) + this->get_channel_field_(TYPE_AC, 0, FLD_IAC_2) +
             this->get_channel_field_(TYPE_AC, 0, FLD_IAC_3);
    case static_cast<uint8_t>(CalcId::CALC_ID_MAX_TEMPERATURE): {
      const float temp = this->get_channel_field_(TYPE_INV, 0, FLD_T);
      if (temp > this->max_temperature_) {
        this->max_temperature_ = temp;
      }
      return this->max_temperature_;
    }
    case static_cast<uint8_t>(CalcId::CALC_ID_MAX_PAC): {
      const float power = this->get_channel_field_(TYPE_AC, 0, FLD_PAC);
      if (power > this->max_daily_power_) {
        this->max_daily_power_ = power;
      }
      return this->max_daily_power_;
    }
    default:
      return 0.0f;
  }
}

void HoymilesStats::reset_daily_maxes_() {
  const ESPTime now = this->time_->now();
  const int32_t date = now.year * 10000 + now.month * 100 + now.day_of_month;
  if (date == this->date_key_) {
    return;
  }
  this->date_key_ = date;
  this->max_temperature_ = 0.0f;
  this->max_daily_power_ = 0.0f;
}

void HoymilesStats::publish_sensors_() {
  if (!this->stats_valid_) {
    return;
  }
  this->reset_daily_maxes_();
  for (uint8_t i = 0; i < this->dc_channel_count_; ++i) {
    if (this->dc_voltage_sensors_[i] != nullptr) {
      this->dc_voltage_sensors_[i]->publish_state(this->get_channel_field_(TYPE_DC, i, FLD_UDC));
    }
    if (this->dc_current_sensors_[i] != nullptr) {
      this->dc_current_sensors_[i]->publish_state(this->get_channel_field_(TYPE_DC, i, FLD_IDC));
    }
    if (this->dc_power_sensors_[i] != nullptr) {
      this->dc_power_sensors_[i]->publish_state(this->get_channel_field_(TYPE_DC, i, FLD_PDC));
    }
    if (this->dc_yield_day_sensors_[i] != nullptr) {
      this->dc_yield_day_sensors_[i]->publish_state(this->get_channel_field_(TYPE_DC, i, FLD_YD));
    }
    if (this->dc_yield_total_sensors_[i] != nullptr) {
      this->dc_yield_total_sensors_[i]->publish_state(this->get_channel_field_(TYPE_DC, i, FLD_YT));
    }
  }
  if (this->ac_voltage_sensor_ != nullptr) {
    this->ac_voltage_sensor_->publish_state(this->get_channel_field_(TYPE_AC, 0, FLD_UAC));
  }
  if (this->ac_current_sensor_ != nullptr) {
    this->ac_current_sensor_->publish_state(this->get_channel_field_(TYPE_AC, 0, FLD_IAC));
  }
  if (this->ac_power_sensor_ != nullptr) {
    this->ac_power_sensor_->publish_state(this->get_channel_field_(TYPE_AC, 0, FLD_PAC));
  }
  if (this->ac_max_daily_power_sensor_ != nullptr) {
    this->ac_max_daily_power_sensor_->publish_state(this->get_channel_field_(TYPE_AC, 0, FLD_MPAC));
  }
  if (this->ac_frequency_sensor_ != nullptr) {
    this->ac_frequency_sensor_->publish_state(this->get_channel_field_(TYPE_AC, 0, FLD_F));
  }
  if (this->ac_power_factor_sensor_ != nullptr) {
    this->ac_power_factor_sensor_->publish_state(this->get_channel_field_(TYPE_AC, 0, FLD_PF));
  }
  if (this->ac_reactive_power_sensor_ != nullptr) {
    this->ac_reactive_power_sensor_->publish_state(this->get_channel_field_(TYPE_AC, 0, FLD_Q));
  }
  if (this->inv_temperature_sensor_ != nullptr) {
    this->inv_temperature_sensor_->publish_state(this->get_channel_field_(TYPE_INV, 0, FLD_T));
  }
  if (this->inv_max_temperature_sensor_ != nullptr) {
    this->inv_max_temperature_sensor_->publish_state(this->get_channel_field_(TYPE_INV, 0, FLD_MT));
  }
  if (this->inv_efficiency_sensor_ != nullptr) {
    this->inv_efficiency_sensor_->publish_state(this->get_channel_field_(TYPE_INV, 0, FLD_EFF));
  }
}

#if defined(USE_ARDUINO) && defined(USE_ESP32) && defined(USE_HOYMILES_RF24)
bool HoymilesStats::init_radio_() {
  this->spi_ = std::make_unique<SPIClass>(this->spi_host_);
  this->radio_ = std::make_unique<RF24>(this->ce_pin_, this->spi_->pinSS());
  if (!this->radio_->begin(this->spi_.get())) {
    return false;
  }
  this->radio_->setDataRate(RF24_250KBPS);
  this->radio_->enableDynamicPayloads();
  this->radio_->setCRCLength(RF24_CRC_16);
  this->radio_->setAddressWidth(5);
  this->radio_->setRetries(0, 0);
  if (!this->radio_->isChipConnected()) {
    return false;
  }
  this->open_reading_pipe_();
  this->radio_->startListening();
  this->radio_ok_ = true;
  return true;
}

void HoymilesStats::open_reading_pipe_() {
  if (this->radio_ == nullptr) {
    return;
  }
  const uint64_t id = this->convert_serial_to_radio_id_(this->dtu_serial_);
  uint8_t address[5];
  radio_address_array(address, id);
  this->radio_->openReadingPipe(1, address);
}

void HoymilesStats::open_writing_pipe_(uint64_t serial) {
  if (this->radio_ == nullptr) {
    return;
  }
  const uint64_t id = this->convert_serial_to_radio_id_(serial);
  uint8_t address[5];
  radio_address_array(address, id);
  this->radio_->stopListening(address);
}

uint8_t HoymilesStats::get_tx_next_channel_() {
  const uint32_t now = ::micros();
  const uint32_t diff = now - this->ref_micros_;
  const uint32_t add_channels = diff / CHANNEL_HOPPING_MICROS + 1;
  this->ref_micros_ = this->ref_micros_ + add_channels * CHANNEL_HOPPING_MICROS;
  const uint32_t delay = this->ref_micros_ - now;
  if (delay < CHANNEL_HOPPING_MICROS) {
    ::delayMicroseconds(delay);
  }
  this->rx_channel_index_ = (this->rx_channel_index_ + add_channels) % this->rx_channels_.size();
  return this->rx_channels_[this->rx_channel_index_];
}

void HoymilesStats::switch_rx_channel_(bool immediately) {
  if (this->radio_ == nullptr) {
    return;
  }
  const uint32_t now = ::micros();
  const uint32_t diff = now - this->ref_micros_;
  if (diff >= CHANNEL_HOPPING_MICROS || immediately) {
    const uint32_t add_channels = diff / CHANNEL_HOPPING_MICROS;
    this->ref_micros_ = this->ref_micros_ + add_channels * CHANNEL_HOPPING_MICROS;
    this->rx_channel_index_ = (this->rx_channel_index_ + add_channels) % this->rx_channels_.size();
    this->radio_->stopListening();
    this->radio_->setChannel(this->rx_channels_[this->rx_channel_index_]);
    this->radio_->startListening();
  }
}

uint8_t HoymilesStats::get_ard_(uint8_t payload_size) {
  const uint8_t idx = std::min<uint8_t>(payload_size, sizeof(ARD) - 1);
  return ARD[idx];
}

void HoymilesStats::request_stats_(time_t now) {
  uint8_t payload[STATS_PAYLOAD_SIZE]{};
  payload[0] = STATS_REQUEST_CMD;
  payload[9] = 0x80;
  payload[10] = STATS_DATA_TYPE;
  payload[11] = 0x00;
  uint8_t target[4];
  uint8_t source[4];
  this->convert_serial_to_packet_id_(target, this->serial_);
  this->convert_serial_to_packet_id_(source, this->dtu_serial_);
  std::memcpy(&payload[1], target, 4);
  std::memcpy(&payload[5], source, 4);
  payload[12] = static_cast<uint8_t>(now >> 24);
  payload[13] = static_cast<uint8_t>(now >> 16);
  payload[14] = static_cast<uint8_t>(now >> 8);
  payload[15] = static_cast<uint8_t>(now);
  const uint16_t crc = crc16(payload + 10, 14, 0xffff, 0xa001);
  payload[24] = static_cast<uint8_t>(crc >> 8);
  payload[25] = static_cast<uint8_t>(crc);
  this->send_payload_(payload, STATS_PAYLOAD_SIZE, this->serial_, STATS_RX_TIMEOUT_MS);
}

void HoymilesStats::request_frame_(uint8_t frame_no) {
  uint8_t payload[REQUEST_PAYLOAD_SIZE]{};
  payload[0] = STATS_REQUEST_CMD;
  payload[9] = frame_no | 0x80;
  uint8_t target[4];
  uint8_t source[4];
  this->convert_serial_to_packet_id_(target, this->serial_);
  this->convert_serial_to_packet_id_(source, this->dtu_serial_);
  std::memcpy(&payload[1], target, 4);
  std::memcpy(&payload[5], source, 4);
  this->send_payload_(payload, REQUEST_PAYLOAD_SIZE, this->serial_, REQUEST_RX_TIMEOUT_MS);
}

bool HoymilesStats::send_payload_(const uint8_t *payload, uint8_t len, uint64_t target_serial, uint32_t timeout_ms) {
  if (this->radio_ == nullptr || len == 0 || len > MAX_RF_PAYLOAD_SIZE) {
    return false;
  }
  uint8_t send[MAX_RF_PAYLOAD_SIZE + 1]{};
  std::memcpy(send, payload, len);
  send[len] = crc8(payload, len, 0x00, 0x01, true);
  const uint8_t send_len = len + 1;
  this->radio_->stopListening();
  this->radio_->setChannel(this->get_tx_next_channel_());
  this->open_writing_pipe_(target_serial);
  this->radio_->setRetries(this->get_ard_(send_len), TX_ART);
  const bool result = this->radio_->write(send, send_len);
  this->radio_->setRetries(0, 0);
  this->open_reading_pipe_();
  this->switch_rx_channel_(true);
  this->busy_ = true;
  this->busy_until_ms_ = App.get_loop_component_start_time() + timeout_ms;
  return result;
}

void HoymilesStats::process_radio_packets_() {
  if (this->radio_ == nullptr) {
    return;
  }
  while (this->radio_->available()) {
    uint8_t len = this->radio_->getDynamicPayloadSize();
    if (len == 0) {
      break;
    }
    if (len > MAX_RF_PAYLOAD_SIZE) {
      len = MAX_RF_PAYLOAD_SIZE;
    }
    std::array<uint8_t, MAX_RF_PAYLOAD_SIZE> fragment{};
    this->radio_->read(fragment.data(), len);
    if (!check_fragment_crc(fragment.data(), len)) {
      continue;
    }
    this->add_rx_fragment_(fragment.data(), len);
  }
}
#endif

}  // namespace esphome::hoymiles
