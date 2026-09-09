/*
 * MotionPhaseDefinition.h
 *
 *  Created on: Nov 16, 2017
 *      Author: farbod
 *
 * 四足接触模式：一个 0–15 的整数，对应四条腿的着地组合。
 *
 * 每条腿占 1 bit，布局（高位在左）：
 *
 *   mode = LF*8 + RF*4 + LH*2 + RH*1
 *        = stanceLegs[0]*8 + stanceLegs[1]*4 + stanceLegs[2]*2 + stanceLegs[3]*1
 *
 *   bit3  bit2  bit1  bit0
 *    LF    RF    LH    RH
 *
 * 常用值：
 *   FLY    =  0   四脚腾空
 *   RF_LH  =  6   对角（右前 + 左后），trot 的一组支撑
 *   LF_RH  =  9   对角（左前 + 右后），trot 的另一组支撑
 *   STANCE = 15   四足全着地
 *
 * gait.info 里写的是名字（"STANCE"、"LF_RH"），CSV 里写的是 0/1 接触标志。
 * 本文件负责 整数 ↔ contact_flag_t ↔ 字符串 三种表示互转。
 */

#pragma once

#include <map>
#include <string>

#include "ocs2_switched_model_interface/core/SwitchedModel.h"

namespace switched_model {
    /** 16 种接触模式。名字里列出的是着地的腿。 */
    enum ModeNumber {
        // {LF, RF, LH, RH}
        FLY = 0,
        RH = 1,
        LH = 2,
        LH_RH = 3,
        RF = 4,
        RF_RH = 5,
        RF_LH = 6,
        RF_LH_RH = 7,
        LF = 8,
        LF_RH = 9,
        LF_LH = 10,
        LF_LH_RH = 11,
        LF_RF = 12,
        LF_RF_RH = 13,
        LF_RF_LH = 14,
        STANCE = 15,
    };

    /** 模式号 → 四条腿的着地标志 {LF, RF, LH, RH}。越界 mode 不改 stanceLegs（保持默认）。 */
    inline contact_flag_t modeNumber2StanceLeg(const size_t &modeNumber) {
        contact_flag_t stanceLegs; // {LF, RF, LH, RH}

        switch (modeNumber) {
            case 0:
                stanceLegs = contact_flag_t{false, false, false, false};
                break; // 0:  0-leg-stance
            case 1:
                stanceLegs = contact_flag_t{false, false, false, true};
                break; // 1:  RH
            case 2:
                stanceLegs = contact_flag_t{false, false, true, false};
                break; // 2:  LH
            case 3:
                stanceLegs = contact_flag_t{false, false, true, true};
                break; // 3:  RH, LH
            case 4:
                stanceLegs = contact_flag_t{false, true, false, false};
                break; // 4:  RF
            case 5:
                stanceLegs = contact_flag_t{false, true, false, true};
                break; // 5:  RF, RH
            case 6:
                stanceLegs = contact_flag_t{false, true, true, false};
                break; // 6:  RF, LH
            case 7:
                stanceLegs = contact_flag_t{false, true, true, true};
                break; // 7:  RF, LH, RH
            case 8:
                stanceLegs = contact_flag_t{true, false, false, false};
                break; // 8:  LF,
            case 9:
                stanceLegs = contact_flag_t{true, false, false, true};
                break; // 9:  LF, RH
            case 10:
                stanceLegs = contact_flag_t{true, false, true, false};
                break; // 10: LF, LH
            case 11:
                stanceLegs = contact_flag_t{true, false, true, true};
                break; // 11: LF, LH, RH
            case 12:
                stanceLegs = contact_flag_t{true, true, false, false};
                break; // 12: LF, RF
            case 13:
                stanceLegs = contact_flag_t{true, true, false, true};
                break; // 13: LF, RF, RH
            case 14:
                stanceLegs = contact_flag_t{true, true, true, false};
                break; // 14: LF, RF, LH
            case 15:
                stanceLegs = contact_flag_t{true, true, true, true};
                break; // 15: 4-leg-stance
            default: ;
        }

        return stanceLegs;
    }

    /**
     * 着地标志 → 模式号。bit 布局：
     *   RH = 1, LH = 2, RF = 4, LF = 8
     * 例如 {true, false, false, true} → LF_RH = 9。
     */
    inline size_t stanceLeg2ModeNumber(const contact_flag_t &stanceLegs) {
        return static_cast<size_t>(stanceLegs[3]) + 2 * static_cast<size_t>(stanceLegs[2]) + 4 * static_cast<size_t>(
                   stanceLegs[1]) +
               8 * static_cast<size_t>(stanceLegs[0]);
    }

    /** 模式号 → 名字，供 gait.info / 日志使用。未知编号得到空字符串。 */
    inline std::string modeNumber2String(const size_t &modeNumber) {
        // build the map from mode number to name
        std::map<size_t, std::string> modeToName;
        modeToName[FLY] = "FLY";
        modeToName[RH] = "RH";
        modeToName[LH] = "LH";
        modeToName[LH_RH] = "LH_RH";
        modeToName[RF] = "RF";
        modeToName[RF_RH] = "RF_RH";
        modeToName[RF_LH] = "RF_LH";
        modeToName[RF_LH_RH] = "RF_LH_RH";
        modeToName[LF] = "LF";
        modeToName[LF_RH] = "LF_RH";
        modeToName[LF_LH] = "LF_LH";
        modeToName[LF_LH_RH] = "LF_LH_RH";
        modeToName[LF_RF] = "LF_RF";
        modeToName[LF_RF_RH] = "LF_RF_RH";
        modeToName[LF_RF_LH] = "LF_RF_LH";
        modeToName[STANCE] = "STANCE";

        return modeToName[modeNumber];
    }

    /** 名字 → 模式号。未知名字得到 0（FLY），调用方应保证名字合法。 */
    inline size_t string2ModeNumber(const std::string &modeString) {
        // build the map from name to mode number
        std::map<std::string, size_t> nameToMode;
        nameToMode["FLY"] = FLY;
        nameToMode["RH"] = RH;
        nameToMode["LH"] = LH;
        nameToMode["LH_RH"] = LH_RH;
        nameToMode["RF"] = RF;
        nameToMode["RF_RH"] = RF_RH;
        nameToMode["RF_LH"] = RF_LH;
        nameToMode["RF_LH_RH"] = RF_LH_RH;
        nameToMode["LF"] = LF;
        nameToMode["LF_RH"] = LF_RH;
        nameToMode["LF_LH"] = LF_LH;
        nameToMode["LF_LH_RH"] = LF_LH_RH;
        nameToMode["LF_RF"] = LF_RF;
        nameToMode["LF_RF_RH"] = LF_RF_RH;
        nameToMode["LF_RF_LH"] = LF_RF_LH;
        nameToMode["STANCE"] = STANCE;

        return nameToMode[modeString];
    }
} // end of namespace switched_model
