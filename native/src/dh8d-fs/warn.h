// dh8d-fs: the complete warning / caution / advisory inventory.
// warn.cpp evaluates every item each frame (trigger logic + training failure hook L:DH8D_FAIL_<ID>) and publishes
//   L:DH8D_W_<ID> (red warning), L:DH8D_C_<ID> (amber caution), L:DH8D_A_<ID> (advisory / message) = 0 / 1.
// cwp.cpp turns the CWP items into panel legends (7 x 14 caution & warning panel, row / col below), master
// WARNING / CAUTION latches, chimes, lamp test (CAUT / ADVSY) and DIM / BRT.
#pragma once
#include "dh8d.h"

namespace dh8d {

enum WKind : unsigned char { WK_W = 0, WK_C = 1, WK_A = 2 };
enum WFlag : unsigned short {
  WF_CWP = 1,        // legend on the caution & warning panel (row / col)
  WF_MASTER = 2,     // coming on triggers MASTER WARNING (red) / MASTER CAUTION (amber) + chime
  WF_STEADY = 4,     // red legend that stays steady in the CAUT lamp test while its own condition is present (ENG OIL PRESS)
  WF_GND_ONLY = 8,   // shown on the ground only (AVIONICS)
  WF_NO_TEST = 16,   // not lit by the advisory lamp test
};

// X(ID, "LEGEND", kind, row, col, flags)   row / col = CWP position (-1 = not on the CWP)
#define DH8D_WARN_ITEMS(X) \
  /* ---- CWP row 1 ---- */ \
  X(PITCH_TRIM, "PITCH TRIM", WK_C, 0, 0, 3) X(L_AC_BUS, "L AC BUS", WK_C, 0, 1, 3) X(PITOT_HEAT_STBY, "PITOT HEAT STBY", WK_C, 0, 2, 3) \
  X(ICE_DETECT_FAIL, "ICE DETECT FAIL", WK_C, 0, 3, 3) X(FLT_COMPT_DUCT_HOT, "FLT COMPT DUCT HOT", WK_C, 0, 4, 3) \
  X(HYD1_ISO_VLV, "#1 HYD ISO VLV", WK_C, 0, 5, 3) X(PEC1, "#1 PEC", WK_C, 0, 6, 3) X(ENG1_FUEL_PRESS, "#1 ENG FUEL PRESS", WK_C, 0, 7, 3) \
  X(ENG2_FUEL_PRESS, "#2 ENG FUEL PRESS", WK_C, 0, 8, 3) X(PEC2, "#2 PEC", WK_C, 0, 9, 3) X(ROLL_SPLR_INBD_GND, "ROLL SPLR INBD GND", WK_C, 0, 10, 3) \
  X(ROLL_SPLR_OUTBD_GND, "ROLL SPLR OUTBD GND", WK_C, 0, 11, 3) X(STALL1_SYST_FAIL, "#1 STALL SYST FAIL", WK_C, 0, 12, 3) \
  X(FLT_DATA_RECORDER, "FLT DATA RECORDER", WK_C, 0, 13, 3) \
  /* ---- CWP row 2 ---- */ \
  X(ELEVATOR_FEEL, "ELEVATOR FEEL", WK_C, 1, 0, 3) X(R_AC_BUS, "R AC BUS", WK_C, 1, 1, 3) X(PITOT_HEAT_1, "PITOT HEAT 1", WK_C, 1, 2, 3) \
  X(PITOT_HEAT_2, "PITOT HEAT 2", WK_C, 1, 3, 3) X(CABIN_DUCT_HOT, "CABIN DUCT HOT", WK_C, 1, 4, 3) X(HYD2_ISO_VLV, "#2 HYD ISO VLV", WK_C, 1, 5, 3) \
  X(BLEED1_HOT, "#1 BLEED HOT", WK_C, 1, 6, 3) X(ENG1_HYD_PUMP, "#1 ENG HYD PUMP", WK_C, 1, 7, 3) X(ENG2_HYD_PUMP, "#2 ENG HYD PUMP", WK_C, 1, 8, 3) \
  X(BLEED2_HOT, "#2 BLEED HOT", WK_C, 1, 9, 3) X(STBY_HYD_PUMP_HOT, "#1 STBY HYD PUMP HOT", WK_C, 1, 10, 3) X(SPLR_OUTBD, "SPLR OUTBD", WK_C, 1, 11, 3) \
  X(STALL2_SYST_FAIL, "#2 STALL SYST FAIL", WK_C, 1, 12, 3) X(GPWS, "GPWS", WK_C, 1, 13, 3) \
  /* ---- CWP row 3 ---- */ \
  X(ELEVATOR_ASYMMETRY, "ELEVATOR ASYMMETRY", WK_C, 2, 0, 3) X(DC_BUS, "DC BUS", WK_C, 2, 1, 3) X(ENG_ADPT_HEAT_1, "ENG ADPT HEAT 1", WK_C, 2, 2, 3) \
  X(ENG_ADPT_HEAT_2, "ENG ADPT HEAT 2", WK_C, 2, 3, 3) X(CABIN_PACK_HOT, "CABIN PACK HOT", WK_C, 2, 4, 3) X(STBY_BATTERY, "STBY BATTERY", WK_C, 2, 5, 3) \
  X(DC_GEN1_HOT, "#1 DC GEN HOT", WK_C, 2, 6, 3) X(DC_GEN1, "#1 DC GEN", WK_C, 2, 7, 3) X(DC_GEN2, "#2 DC GEN", WK_C, 2, 8, 3) \
  X(DC_GEN2_HOT, "#2 DC GEN HOT", WK_C, 2, 9, 3) X(ROLL_SPLR_INBD_HYD, "ROLL SPLR INBD HYD", WK_C, 2, 10, 3) \
  X(ROLL_SPLR_OUTBD_HYD, "ROLL SPLR OUTBD HYD", WK_C, 2, 11, 3) X(PUSHER_SYST_FAIL, "PUSHER SYST FAIL", WK_C, 2, 12, 3) \
  X(PARKING_BRAKE, "PARKING BRAKE", WK_C, 2, 13, 3) \
  /* ---- CWP row 4 ---- */ \
  X(ELEVATOR_PRESS, "ELEVATOR PRESS", WK_C, 3, 0, 3) X(L_TRU, "L TRU", WK_C, 3, 1, 3) X(WSHLD_CTRL, "WSHLD CTRL", WK_C, 3, 2, 3) \
  X(PROP_DEICE, "PROP DEICE", WK_C, 3, 3, 3) X(FLT_COMPT_PACK_HOT, "FLT COMPT PACK HOT", WK_C, 3, 4, 3) X(MAIN_BATTERY, "MAIN BATTERY", WK_C, 3, 5, 3) \
  X(AC_GEN1_HOT, "#1 AC GEN HOT", WK_C, 3, 6, 3) X(AC_GEN1, "#1 AC GEN", WK_C, 3, 7, 3) X(AC_GEN2, "#2 AC GEN", WK_C, 3, 8, 3) \
  X(AC_GEN2_HOT, "#2 AC GEN HOT", WK_C, 3, 9, 3) X(RUD1_HYD, "#1 RUD HYD", WK_C, 3, 10, 3) X(RUD2_HYD, "#2 RUD HYD", WK_C, 3, 11, 3) \
  X(INBD_ANTI_SKID, "INBD ANTI SKID", WK_C, 3, 12, 3) X(OUTBD_ANTI_SKID, "OUTBD ANTI SKID", WK_C, 3, 13, 3) \
  /* ---- CWP row 5 ---- */ \
  X(HYD3_PUMP, "#3 STBY HYD PUMP", WK_C, 4, 0, 3) X(R_TRU, "R TRU", WK_C, 4, 1, 3) X(WSHLD_HOT, "WSHLD HOT", WK_C, 4, 2, 3) \
  X(DEICE_TIMER, "DEICE TIMER", WK_C, 4, 3, 3) X(L_TRU_HOT, "L TRU HOT", WK_C, 4, 4, 3) X(AUX_BATTERY, "AUX BATTERY", WK_C, 4, 5, 3) \
  X(HYD1_FLUID_HOT, "#1 HYD FLUID HOT", WK_C, 4, 6, 3) X(ENG1_FADEC, "#1 ENG FADEC", WK_C, 4, 7, 3) X(ENG2_FADEC, "#2 ENG FADEC", WK_C, 4, 8, 3) \
  X(HYD2_FLUID_HOT, "#2 HYD FLUID HOT", WK_C, 4, 9, 3) X(RUD_CTRL, "RUD CTRL", WK_C, 4, 10, 3) X(FLAP_DRIVE, "FLAP DRIVE", WK_C, 4, 11, 3) \
  X(LDG_GEAR_INOP, "LDG GEAR INOP", WK_C, 4, 12, 3) X(WT_ON_WHEELS, "WT ON WHEELS", WK_C, 4, 13, 3) \
  /* ---- CWP row 6 ---- */ \
  X(EMER_LTS_DISARMED, "EMER LTS DISARMED", WK_C, 5, 0, 3) X(INTERNAL_BAGG_DOOR, "INTERNAL BAGG DOOR", WK_C, 5, 1, 3) \
  X(SIDE_WDO_HOT, "SIDE WDO HOT", WK_C, 5, 2, 3) X(DEICE_PRESS, "DEICE PRESS", WK_C, 5, 3, 3) X(R_TRU_HOT, "R TRU HOT", WK_C, 5, 4, 3) \
  X(AVIONICS, "AVIONICS", WK_C, 5, 5, 3 | WF_GND_ONLY) X(FUEL_FLTR1_BYPASS, "#1 FUEL FLTR BYPASS", WK_C, 5, 6, 3) \
  X(TANK1_FUEL_LOW, "#1 TANK FUEL LOW", WK_C, 5, 7, 3) X(TANK2_FUEL_LOW, "#2 TANK FUEL LOW", WK_C, 5, 8, 3) \
  X(FUEL_FLTR2_BYPASS, "#2 FUEL FLTR BYPASS", WK_C, 5, 9, 3) X(APU, "APU", WK_C, 5, 10, 3) X(FLAP_POWER, "FLAP POWER", WK_C, 5, 11, 3) \
  X(NOSE_STEERING, "NOSE STEERING", WK_C, 5, 12, 3) X(FUELING_ON, "FUELING ON", WK_C, 5, 13, 1) \
  /* ---- CWP row 7 (red; cols 4, 5 blank) ---- */ \
  X(CABIN_PRESS, "CABIN PRESS", WK_W, 6, 0, 3) X(CHECK_FIRE_DET, "CHECK FIRE DET", WK_W, 6, 1, 3) X(SMOKE, "SMOKE", WK_W, 6, 2, 3) \
  X(TOUCHED_RUNWAY, "TOUCHED RUNWAY", WK_W, 6, 3, 3) X(ENG1_OIL_PRESS, "#1 ENG OIL PRESS", WK_W, 6, 6, 3 | WF_STEADY) \
  X(ENG1_FADEC_FAIL, "#1 ENG FADEC FAIL", WK_W, 6, 7, 3) X(ENG2_FADEC_FAIL, "#2 ENG FADEC FAIL", WK_W, 6, 8, 3) \
  X(ENG2_OIL_PRESS, "#2 ENG OIL PRESS", WK_W, 6, 9, 3 | WF_STEADY) X(STBY_BAT_HOT, "STBY BAT HOT", WK_W, 6, 10, 3) \
  X(AUX_BAT_HOT, "AUX BAT HOT", WK_W, 6, 11, 3) X(MAIN_BAT_HOT, "MAIN BAT HOT", WK_W, 6, 12, 3) X(FUSELAGE_DOORS, "FUSELAGE DOORS", WK_W, 6, 13, 3) \
  /* ---- glareshield / instrument panel warnings ---- */ \
  X(ENG1_FIRE, "ENGINE 1 FIRE", WK_W, -1, -1, WF_MASTER) X(ENG2_FIRE, "ENGINE 2 FIRE", WK_W, -1, -1, WF_MASTER) \
  X(PULL_UP, "PULL UP", WK_W, -1, -1, 0) X(AP_DISENG, "A/P DISENG", WK_W, -1, -1, 0) X(TO_CONFIG, "T/O WARNING", WK_W, -1, -1, 0) \
  X(STALL, "STALL WARNING", WK_W, -1, -1, 0) X(PUSHER, "STICK PUSHER", WK_W, -1, -1, 0) X(OVERSPEED, "OVERSPEED", WK_W, -1, -1, 0) \
  X(GEAR_WARN, "LANDING GEAR WARNING", WK_W, -1, -1, 0) X(TCAS_RA, "TCAS RA", WK_W, -1, -1, 0) \
  X(CABIN_ALT_HI, "CABIN ALT > 10000", WK_W, -1, -1, 0) \
  /* ---- cautions outside the CWP (glareshield lamps, ED / PFD / MFD amber messages) ---- */ \
  X(BELOW_GS, "BELOW G/S", WK_C, -1, -1, 0) X(GPWS_ALERT, "GPWS (caution alert)", WK_C, -1, -1, 0) X(TCAS_TA, "TRAFFIC", WK_C, -1, -1, 0) \
  X(ENG1_HOT, "ENG 1 HOT (ITT)", WK_C, -1, -1, WF_MASTER) X(ENG2_HOT, "ENG 2 HOT (ITT)", WK_C, -1, -1, WF_MASTER) \
  X(ED_ICE_DETECTED, "ICE DETECTED (ED amber)", WK_C, -1, -1, 0) \
  X(FUEL_IMBALANCE, "FUEL IMBALANCE (ED)", WK_C, -1, -1, 0) X(OIL_TEMP_LOW_DEICE, "OIL TEMP < 65 C PROP DEICE", WK_C, -1, -1, 0) \
  X(BRAKE_HOT_L, "BRAKE HOT L", WK_C, -1, -1, 0) X(BRAKE_HOT_R, "BRAKE HOT R", WK_C, -1, -1, 0) \
  X(MISTRIM, "TRIM NOSE UP/DN / L/R WING DN", WK_C, -1, -1, 0) X(AP_PITCH_TRIM_FAIL, "AP PITCH TRIM FAIL", WK_C, -1, -1, 0) \
  X(AUTO_TRIM_FAIL, "AUTO TRIM FAIL", WK_C, -1, -1, 0) X(AFCS_FAIL, "AFCS FAIL", WK_C, -1, -1, 0) \
  X(AFCS_CTRL_INOP, "AFCS CONTROLLER INOP", WK_C, -1, -1, 0) X(L_FD_FAIL, "L FD", WK_C, -1, -1, 0) X(R_FD_FAIL, "R FD", WK_C, -1, -1, 0) \
  X(YD_NOT_CENTERED, "YD NOT CENTERED", WK_C, -1, -1, 0) X(HDG_FAIL_1, "HDG FAIL (PFD 1)", WK_C, -1, -1, 0) X(HDG_FAIL_2, "HDG FAIL (PFD 2)", WK_C, -1, -1, 0) \
  X(ATT_FAIL_1, "ATT FAIL (PFD 1)", WK_C, -1, -1, 0) X(ATT_FAIL_2, "ATT FAIL (PFD 2)", WK_C, -1, -1, 0) X(ROLL_MISMATCH, "ROLL MISMATCH", WK_C, -1, -1, 0) \
  X(PITCH_MISMATCH, "PITCH MISMATCH", WK_C, -1, -1, 0) X(HDG_MISMATCH, "HDG MISMATCH", WK_C, -1, -1, 0) \
  X(IAS_FAIL_1, "IAS FAIL (PFD 1)", WK_C, -1, -1, 0) X(IAS_FAIL_2, "IAS FAIL (PFD 2)", WK_C, -1, -1, 0) \
  X(ALT_FAIL_1, "ALT FAIL (PFD 1)", WK_C, -1, -1, 0) X(ALT_FAIL_2, "ALT FAIL (PFD 2)", WK_C, -1, -1, 0) X(IVSI_FAIL, "IVSI FAIL", WK_C, -1, -1, 0) \
  X(IAS_MISMATCH, "IAS MISMATCH", WK_C, -1, -1, 0) X(ALT_MISMATCH, "ALT MISMATCH", WK_C, -1, -1, 0) \
  X(CHECK_PFD1, "CHECK PFD 1", WK_C, -1, -1, 0) X(CHECK_PFD2, "CHECK PFD 2", WK_C, -1, -1, 0) X(CHECK_ED, "CHECK ED", WK_C, -1, -1, 0) \
  X(HOT_DISPLAYS, "HOT DISPLAYS", WK_C, -1, -1, 0) X(FANS_FAIL, "FANS FAIL", WK_C, -1, -1, 0) X(TCAS_FAIL, "TCAS FAIL", WK_C, -1, -1, 0) \
  X(RA_FAIL, "RA1 / RA2 FAIL", WK_C, -1, -1, 0) X(CAT2_FAIL, "CAT 2 FAIL", WK_C, -1, -1, 0) \
  X(EXCESS_DEV, "EXCESSIVE DEVIATION (LOC / GS)", WK_C, -1, -1, 0) X(AF_TEST_FAIL, "A/F TEST FAILED / ABORT", WK_C, -1, -1, 0) \
  /* ---- advisories (switchlight / panel lamps and white ED / PFD messages) ---- */ \
  X(FIRE1_FAULT_A, "ENG 1 FAULT A", WK_A, -1, -1, 0) X(FIRE1_FAULT_B, "ENG 1 FAULT B", WK_A, -1, -1, 0) \
  X(FIRE2_FAULT_A, "ENG 2 FAULT A", WK_A, -1, -1, 0) X(FIRE2_FAULT_B, "ENG 2 FAULT B", WK_A, -1, -1, 0) \
  X(BTL_LOW_FWD, "FWD BTL LOW", WK_A, -1, -1, 0) X(BTL_LOW_AFT, "AFT BTL LOW", WK_A, -1, -1, 0) X(APU_BTL_LOW, "APU BTL LOW", WK_A, -1, -1, 0) \
  X(ENG1_HANDLE_LT, "ENG 1 PULL FUEL/HYD OFF handle light", WK_A, -1, -1, 0) X(ENG2_HANDLE_LT, "ENG 2 PULL FUEL/HYD OFF handle light", WK_A, -1, -1, 0) \
  X(ENG1_VALVES_CLOSED, "ENG 1 FUEL / HYD VALVE CLOSED", WK_A, -1, -1, 0) X(ENG2_VALVES_CLOSED, "ENG 2 FUEL / HYD VALVE CLOSED", WK_A, -1, -1, 0) \
  X(FWD_BTL_ARM, "FWD BTL ARM", WK_A, -1, -1, 0) X(AFT_BTL_ARM, "AFT BTL ARM", WK_A, -1, -1, 0) \
  X(APU_FIRE, "APU FIRE", WK_A, -1, -1, 0) X(APU_FAULT, "APU FIRE DET FAULT", WK_A, -1, -1, 0) X(APU_BTL_ARM, "APU BTL ARM", WK_A, -1, -1, 0) \
  X(APU_FAIL, "APU FAIL", WK_A, -1, -1, 0) X(APU_GEN_WARN, "APU GEN WARN", WK_A, -1, -1, 0) X(APU_GEN_OHT, "APU GEN OHT", WK_A, -1, -1, 0) \
  X(APU_STARTER, "APU STARTER", WK_A, -1, -1, 0) X(APU_RUN, "APU RUN", WK_A, -1, -1, 0) X(APU_FUEL_VALVE_OPEN, "APU FUEL VALVE OPEN", WK_A, -1, -1, 0) \
  X(APU_FUEL_VALVE_CLOSED, "APU FUEL VALVE CLOSED", WK_A, -1, -1, 0) X(APU_BL_AIR_OPEN, "APU BL AIR OPEN", WK_A, -1, -1, 0) \
  X(SMOKE_FWD, "BAGGAGE FWD SMOKE", WK_A, -1, -1, 0) X(SMOKE_AFT, "BAGGAGE AFT SMOKE", WK_A, -1, -1, 0) X(SMOKE_EXTG, "SMOKE / EXTG", WK_A, -1, -1, 0) \
  X(BAGG_VENT, "VENT INLT / VENT OTLT", WK_A, -1, -1, 0) \
  X(PTU_FAIL, "PTU CNTRL FAIL", WK_A, -1, -1, 0) X(STBY_HYD_ON, "STBY HYD PRESS ON", WK_A, -1, -1, 0) X(HYD3_ISO_OPEN, "HYD #3 ISOL VLV OPEN", WK_A, -1, -1, 0) \
  X(AUX_PUMP1_ON, "TANK 1 AUX PUMP ON", WK_A, -1, -1, 0) X(AUX_PUMP2_ON, "TANK 2 AUX PUMP ON", WK_A, -1, -1, 0) \
  X(FUEL_XFER, "FUEL XFER", WK_A, -1, -1, 0) \
  X(ICE_DETECTED, "ICE DETECTED (overhead)", WK_A, -1, -1, 0) X(ED_ICE_DETECTED_W, "ICE DETECTED (ED white)", WK_A, -1, -1, 0) \
  X(INCR_REF_SPEED, "INCR REF SPEED (ED white)", WK_A, -1, -1, 0) X(PROPS, "PROPS (prop heater cycling)", WK_A, -1, -1, 0) \
  X(DEICE_BOOTS, "WING / TAIL boot lights", WK_A, -1, -1, 0) X(INTAKE1_HTR, "ENG 1 INTAKE OPEN / HTR", WK_A, -1, -1, 0) \
  X(INTAKE2_HTR, "ENG 2 INTAKE OPEN / HTR", WK_A, -1, -1, 0) X(PRESS_FAULT, "CABIN ALT FAULT", WK_A, -1, -1, WF_NO_TEST) \
  X(AF_SELECT, "A/F SELECT", WK_A, -1, -1, 0) X(AF_ARM, "A/F ARM", WK_A, -1, -1, 0) X(UPTRIM, "UPTRIM", WK_A, -1, -1, 0) \
  X(RDC_NP_LDG, "REDUCED NP LANDING", WK_A, -1, -1, 0) X(POWERPLANT, "POWERPLANT", WK_A, -1, -1, 0) \
  X(FADEC_DU, "FADEC 1 / DU, FADEC 2 / DU", WK_A, -1, -1, 0) X(IFC_FAIL, "IOP / IOM / WTG FAIL", WK_A, -1, -1, 0) \
  X(GPWS_IF_FAIL, "GPWS I/F FAIL", WK_A, -1, -1, 0) X(PROP_GND_RANGE, "PROPELLER GROUND RANGE", WK_A, -1, -1, 0) \
  X(GEAR_DOOR_OPEN, "GEAR DOOR OPEN", WK_A, -1, -1, 0) X(GEAR_FMSAFE, "GEAR FMSAFE (amber gear lamps)", WK_A, -1, -1, 0) \
  X(STEERING_INOP, "STEERING INOP", WK_A, -1, -1, 0) X(TERR_INHIBIT, "TERRAIN INHIBIT", WK_A, -1, -1, 0) \
  X(GPWS_FLAP_OVRD, "GPWS FLAP OVRD", WK_A, -1, -1, 0) X(MINIMUMS, "MINIMUMS / DH", WK_A, -1, -1, 0) \
  X(STALL_PUSHER_OFF, "STICK PUSHER OFF", WK_A, -1, -1, 0) X(ELEV_TRIM_OFF, "ELEVATOR TRIM SHUTOFF", WK_A, -1, -1, 0) \
  X(EMER_LT_ON, "EMER LIGHTS ON", WK_A, -1, -1, 0) X(CAT2, "CAT 2 (dual FD)", WK_A, -1, -1, 0) \
  X(FUEL_TEMP1, "#1 FUEL TEMP (ED amber)", WK_A, -1, -1, 0) X(FUEL_TEMP2, "#2 FUEL TEMP (ED amber)", WK_A, -1, -1, 0) \
  X(XFER_FAIL, "FUEL XFER VALVE FAIL (MFD)", WK_A, -1, -1, 0) X(EXT_DC_LOW, "EXT DC LOW / TRIP (MFD ELEC)", WK_A, -1, -1, 0) X(BAGG_DOOR, "BAGG DOOR (internal)", WK_A, -1, -1, 0) \
  /* ---- baggage compartment extinguishing ---- */ \
  X(BAGG_FWD_BTL_ARM, "BAGGAGE FWD BTL ARM", WK_A, -1, -1, 0) X(BAGG_AFT_BTL_ARM, "BAGGAGE AFT BTL ARM", WK_A, -1, -1, 0) \
  X(BAGG_FWD_BTL_LOW, "BAGGAGE FWD BTL LOW", WK_A, -1, -1, 0) X(BAGG_AFT_BTL_LOW, "BAGGAGE AFT BTL LOW", WK_A, -1, -1, 0) \
  X(SMOKE_EXTG_FWD, "FWD SMOKE / EXTG", WK_A, -1, -1, 0) X(SMOKE_EXTG_AFT, "AFT SMOKE / EXTG", WK_A, -1, -1, 0) \
  X(VENT_INLT_CLSD, "VENT INLT CLOSED", WK_A, -1, -1, 0) X(VENT_OTLT_CLSD, "VENT OTLT CLOSED", WK_A, -1, -1, 0) \
  /* ---- fire plate lamps (one L:var per lamp) ---- */ \
  X(BTL_LOW, "BTL LOW (engine bottle FWD or AFT)", WK_A, -1, -1, 0) \
  X(ENG1_FUEL_VLV_OPEN, "ENG 1 FUEL VALVE OPEN", WK_A, -1, -1, 0) X(ENG1_FUEL_VLV_CLOSED, "ENG 1 FUEL VALVE CLOSED", WK_A, -1, -1, 0) \
  X(ENG1_HYD_VLV_OPEN, "ENG 1 HYD VALVE OPEN", WK_A, -1, -1, 0) X(ENG1_HYD_VLV_CLOSED, "ENG 1 HYD VALVE CLOSED", WK_A, -1, -1, 0) \
  X(ENG2_FUEL_VLV_OPEN, "ENG 2 FUEL VALVE OPEN", WK_A, -1, -1, 0) X(ENG2_FUEL_VLV_CLOSED, "ENG 2 FUEL VALVE CLOSED", WK_A, -1, -1, 0) \
  X(ENG2_HYD_VLV_OPEN, "ENG 2 HYD VALVE OPEN", WK_A, -1, -1, 0) X(ENG2_HYD_VLV_CLOSED, "ENG 2 HYD VALVE CLOSED", WK_A, -1, -1, 0)

enum WId : int {
#define DH8D_WX_ENUM(ID, LEG, K, R, C, F) W_##ID,
  DH8D_WARN_ITEMS(DH8D_WX_ENUM)
#undef DH8D_WX_ENUM
  W_COUNT
};
struct WDef { const char *id, *legend; WKind kind; signed char row, col; unsigned short flags; };
extern const WDef kWarn[W_COUNT];
constexpr int CWP_ROWS = 7, CWP_COLS = 14;

struct WarnState {
  bool raw[W_COUNT];       // trigger condition (after inhibits) before test / power gating
  bool on[W_COUNT];        // published state (L:DH8D_W_ / _C_ / _A_)
  bool flash[W_COUNT];     // red CWP legend flashing (warning not yet acknowledged with MASTER WARNING)
  bool test_caut, test_advsy, live;   // lamp tests, CWP powered + past its 2 s power-up self test
  bool bell_silenced;      // fire bell silenced (ENGINE FIRE light or MASTER WARNING pressed)
  bool trim_motion;        // pitch trim in motion tone
};
extern WarnState WS;
int warn_find(const char *legend);   // kWarn index by legend (exact, case sensitive) or -1

}  // namespace dh8d
