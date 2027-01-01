#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "efb.h"
#include "../keep.h"
#include "../../core/core_int.h"
#include "../warn.h"
#include "../pwr.h"
#include "../sys.h"
#include "../cb.h"

namespace dh8d {
namespace efb {

// ATA order. kFailCat = the short name on the category tile (also its tap tag), kFailAta / kFailCatLong = tile top line and
// page title.
const char *const kFailCat[] = {"Air & press.", "Auto flight", "Electrical", "Batt. & GPU", "Fire & smoke", "Flt controls", "Fuel", "Hydraulics",
                                "Ice & rain", "Displays", "Landing gear", "Navigation", "APU", "Doors", "Propellers", "Engines"};
const int kFailCatN = 16;
// kFailAta / kFailCatLong are declared extern in efb.h (external linkage: efb_pages2.cpp reads them).
const char *const kFailAta[] = {"21 35 36", "22", "24", "24", "26", "27", "28", "29", "30", "31", "32", "34", "49", "52", "61", "71-80"};
const char *const kFailCatLong[] = {"Air conditioning, pressurization, oxygen", "Auto flight", "Electrical power", "Batteries, ground power, ESS buses, breakers",
                                    "Fire protection", "Flight controls", "Fuel", "Hydraulic power", "Ice and rain protection",
                                    "Displays and recording", "Landing gear", "Navigation", "Auxiliary power unit", "Doors", "Propellers",
                                    "Engines and engine controls"};
// key: L:DH8D_FAIL_<KEY> (several joined by + are set together; KEY=N sets the value N), or the MSFS toggle event (sim).
// Two columns of 8 = one page; a group with more items pages (Displays, flight controls, engines).
const FailItem kFail[] = {
  {"#1 bleed hot", "BLEED1_HOT", 0, false},
  {"#2 bleed hot", "BLEED2_HOT", 0, false},
  {"Cabin pack hot", "PACK_HOT_CAB", 0, false},
  {"Flight deck pack hot", "PACK_HOT_FD", 0, false},
  {"Cabin duct overheat", "DUCT_HOT_CAB", 0, false},
  {"Flight deck duct overheat", "DUCT_HOT_FD", 0, false},
  {"Cabin pressure controller", "PRESS", 0, false},
  {"Rapid depressurization", "DEPRESS", 0, false},
  {"Aft safety valve stuck shut", "AFT_SAFETY", 0, false},
  {"Cabin pressure indicators", "CAB_IND", 0, false},
  {"Crew oxygen leak", "OXY_LEAK", 0, false},
  {"Crew oxygen cylinder overpressure", "OXY_OVERPRESS", 0, false},
  {"Crew oxygen cylinder valve closed", "OXY_VALVE", 0, false},
  {"Avionics cooling fans", "AVIONICS_FANS", 0, false},
  {"One avionics cooling fan", "AVX_FAN1", 0, false},
  {"Noise and vibration system", "NVS", 0, false},
  {"Cracked windshield (outer ply)", "WSHLD_CRACK", 0, false},
  {"#1 bleed hot light by mistake", "BLEED1_HOT_LT", 0, false},
  {"#2 bleed hot light by mistake", "BLEED2_HOT_LT", 0, false},
  {"Cabin temperature reads too high", "CAB_T_IND", 0, false},
  {"AFCS computer (autopilot, yaw damper)", "AFCS_FAIL", 1, false},
  {"AFCS controller (glareshield panel)", "AFCS_CTRL_INOP", 1, false},
  {"Left flight director", "L_FD_FAIL", 1, false},
  {"Right flight director", "R_FD_FAIL", 1, false},
  {"AP pitch trim", "AP_PITCH_TRIM_FAIL", 1, false},
  {"Auto trim", "AUTO_TRIM_FAIL", 1, false},
  {"CAT 2 monitor", "CAT2_FAIL", 1, false},
  {"Yaw damper not centered", "YD_NOT_CENTERED", 1, false},
  {"DC generator 1", "DC_GEN1", 2, false},
  {"DC generator 2", "DC_GEN2", 2, false},
  {"DC generator 1 overheat", "DC_GEN_HOT1", 2, false},
  {"DC generator 2 overheat", "DC_GEN_HOT2", 2, false},
  {"AC generator 1", "AC_GEN1", 2, false},
  {"AC generator 2", "AC_GEN2", 2, false},
  {"AC generator 1 overheat", "AC_GEN_HOT1", 2, false},
  {"AC generator 2 overheat", "AC_GEN_HOT2", 2, false},
  {"Left TRU", "TRU_L", 2, false},
  {"Right TRU", "TRU_R", 2, false},
  {"Left TRU overheat", "TRU_HOT_L", 2, false},
  {"Right TRU overheat", "TRU_HOT_R", 2, false},
  {"Left main DC bus fault", "L_MAIN_BUS", 2, false},
  {"Right main DC bus fault", "R_MAIN_BUS", 2, false},
  {"Left main DC bus lost, no DC BUS light", "L_MAIN_OPEN", 2, false},
  {"Right main DC bus lost, no DC BUS light", "R_MAIN_OPEN", 2, false},
  {"Left secondary DC bus short", "L_SEC_BUS", 2, false},
  {"Right secondary DC bus short", "R_SEC_BUS", 2, false},
  {"Left AC bus fault", "L_AC_BUS", 2, false},
  {"Right AC bus fault", "R_AC_BUS", 2, false},
  {"Main battery overheat", "BATT_HOT_MAIN", 3, false},
  {"Aux battery overheat", "BATT_HOT_AUX", 3, false},
  {"Standby battery overheat", "BATT_HOT_STBY", 3, false},
  {"DC ground power: low voltage (trips off)", "GPU_LOW", 3, false},
  {"AC ground power: out of limits", "GPU_AC", 3, false},
  {"Left essential DC bus fault", "L_ESS_BUS", 3, false},
  {"Right essential DC bus fault", "R_ESS_BUS", 3, false},
  {"CB trips: FLAPS CONT (L7)", "CB_FLAPS_CONT", 3, false},
  {"CB trips: GPWS (A1)", "CB_GPWS", 3, false},
  {"CB trips: ISI (H1)", "CB_ISI", 3, false},
  {"CB trips: VHF COMM 1", "CB_VHF1", 3, false},
  {"CB trips: PFD 1", "CB_PFD1", 3, false},
  {"CB trips: L TRU", "CB_TRU_L", 3, false},
  {"CB trips: TANK 1 AUX PUMP", "CB_AUX_PUMP1", 3, false},
  {"Engine 1 fire", "ENG1_FIRE", 4, false},
  {"Engine 2 fire", "ENG2_FIRE", 4, false},
  {"Engine 1 fire (needs both bottles)", "ENG1_FIRE_PERSIST", 4, false},
  {"Engine 2 fire (needs both bottles)", "ENG2_FIRE_PERSIST", 4, false},
  {"APU fire", "APU_FIRE", 4, false},
  {"APU fire, bottle does not fire itself", "APU_FIRE=2", 4, false},
  {"Engine 1 fire detection loop A", "FIRE_LOOP1", 4, false},
  {"Engine 2 fire detection loop A", "FIRE_LOOP2", 4, false},
  {"Engine 1 fire detection loop B", "FIRE_LOOP1B", 4, false},
  {"Engine 2 fire detection loop B", "FIRE_LOOP2B", 4, false},
  {"Forward fire bottle pressure low", "BTL_LOW_FWD", 4, false},
  {"Aft fire bottle pressure low", "BTL_LOW_AFT", 4, false},
  {"Baggage smoke, forward", "SMOKE_FWD", 4, false},
  {"Baggage smoke, aft", "SMOKE_AFT", 4, false},
  {"Lavatory smoke", "SMOKE_LAV", 4, false},
  {"Smoke from the air conditioning", "SMOKE_AIRCOND", 4, false},
  {"Electrical smoke", "SMOKE_ELEC", 4, false},
  {"Pitch control jam", "PITCH_JAM", 5, false},
  {"Roll control jam", "ROLL_JAM", 5, false},
  {"Rudder pedals jammed", "RUD_JAM", 5, false},
  {"Rudder actuator 1 (lower)", "RUD_ACT1", 5, false},
  {"Rudder actuator 2 (upper)", "RUD_ACT2", 5, false},
  {"Inboard roll spoilers uncommanded", "SPLR_JAM1", 5, false},
  {"Outboard roll spoilers uncommanded", "SPLR_JAM2", 5, false},
  {"Roll spoiler cables", "SPLR_CABLE", 5, false},
  {"Outboard spoiler lock-out", "SPLR_OUTBD_LOCK", 5, false},
  {"Inboard spoilers ground mode", "ROLL_SPLR_INBD_GND", 5, false},
  {"Outboard spoilers ground mode", "ROLL_SPLR_OUTBD_GND", 5, false},
  {"Flap drive", "FLAP_DRIVE", 5, false},
  {"Rudder control", "RUD_CTRL", 5, false},
  {"Pitch trim", "PITCH_TRIM", 5, false},
  {"Elevator feel", "ELEVATOR_FEEL", 5, false},
  {"Stall warning system 1", "STALL1_SYST_FAIL", 5, false},
  {"Stall warning system 2", "STALL2_SYST_FAIL", 5, false},
  {"Stick shaker 1", "SHAKER1", 5, false},
  {"Stick shaker 2", "SHAKER2", 5, false},
  {"Angle of attack vane 1 jammed", "AOA_VANE1", 5, false},
  {"Angle of attack vane 2 jammed", "AOA_VANE2", 5, false},
  {"Stick pusher system", "PUSHER_SYST_FAIL", 5, false},
  {"Stick pusher, breaker reset needed", "PUSHER_SYST_FAIL=2", 5, false},
  {"Pitch trim switch stuck NOSE UP", "ELEV_TRIM_SW=1", 5, false},
  {"Pitch trim switch stuck NOSE DN", "ELEV_TRIM_SW=2", 5, false},
  {"Pitch trim indicator", "ETRIM_IND", 5, false},
  {"Aileron trim runaway left", "AIL_TRIM_RUNAWAY=1", 5, false},
  {"Aileron trim runaway right", "AIL_TRIM_RUNAWAY=2", 5, false},
  {"Rudder trim runaway left", "RUD_TRIM_RUNAWAY=1", 5, false},
  {"Rudder trim runaway right", "RUD_TRIM_RUNAWAY=2", 5, false},
  {"Flap drive, half speed", "FLAP_DRIVE=2", 5, false},
  {"Flap asymmetry", "FLAP_ASYM", 5, false},
  {"Aux fuel pump 1", "AUX_PUMP1", 6, false},
  {"Aux fuel pump 2", "AUX_PUMP2", 6, false},
  {"Engine 1 fuel pump", "ENG_FUEL_PUMP1", 6, false},
  {"Engine 1 fuel pump, no flow", "ENG_FUEL_PUMP1=2", 6, false},
  {"Engine 2 fuel pump", "ENG_FUEL_PUMP2", 6, false},
  {"Engine 2 fuel pump, no flow", "ENG_FUEL_PUMP2=2", 6, false},
  {"Fuel leak, left wing", "FUEL_LEAK_L", 6, false},
  {"Fuel leak, right wing", "FUEL_LEAK_R", 6, false},
  {"#1 fuel filter bypass", "FUEL_FLTR1", 6, false},
  {"#2 fuel filter bypass", "FUEL_FLTR2", 6, false},
  {"#1 fuel filter bypass, contamination", "FUEL_FLTR1=2", 6, false},
  {"#2 fuel filter bypass, contamination", "FUEL_FLTR2=2", 6, false},
  {"Tank 1 quantity indication", "FUEL_QTY1", 6, false},
  {"Tank 2 quantity indication", "FUEL_QTY2", 6, false},
  {"#1 fuel heater control", "FUEL_HTR1", 6, false},
  {"#2 fuel heater control", "FUEL_HTR2", 6, false},
  {"Transfer valve", "XFER_VALVE", 6, false},
  {"Tank 1 full sensor (refuelling)", "RFL_HLS1", 6, false},
  {"Tank 2 full sensor (refuelling)", "RFL_HLS2", 6, false},
  {"Tank 1 refuel valve stays shut", "RFL_SOV1", 6, false},
  {"Tank 2 refuel valve stays shut", "RFL_SOV2", 6, false},
  {"No. 1 hydraulic leak", "HYD1_LEAK", 7, false},
  {"No. 2 hydraulic leak", "HYD2_LEAK", 7, false},
  {"No. 3 hydraulic leak", "HYD3_LEAK", 7, false},
  {"Engine 1 hydraulic pump", "EDP1", 7, false},
  {"Engine 2 hydraulic pump", "EDP2", 7, false},
  {"No. 3 hydraulic pump", "HYD3_PUMP", 7, false},
  {"Standby hydraulic pump overheat", "STBY_PUMP_HOT", 7, false},
  {"PTU", "PTU", 7, false},
  {"No. 1 hydraulic fluid overheat", "HYD1_HOT", 7, false},
  {"No. 2 hydraulic fluid overheat", "HYD2_HOT", 7, false},
  {"No. 1 hydraulic overheat (runaway)", "HYD1_HOT=2", 7, false},
  {"No. 2 hydraulic overheat (runaway)", "HYD2_HOT=2", 7, false},
  {"De-ice boot leak, left side", "DEICE_LEAK1", 8, false},
  {"De-ice boot leak, right side", "DEICE_LEAK2", 8, false},
  {"De-ice distributor valve stuck, left", "DEICE_LEAK1=2", 8, false},
  {"Left outboard wing boot stays flat", "BOOT_L=1", 8, false},
  {"Right inboard wing boot stays flat", "BOOT_R=4", 8, false},
  {"Engine 1 intake boot stays flat", "BOOT_L=7", 8, false},
  {"Engine 2 intake boot stays flat", "BOOT_R=7", 8, false},
  {"De-ice timer", "DEICE_TIMER", 8, false},
  {"Propeller de-ice controller", "PROP_DEICE", 8, false},
  {"Prop de-ice controller latch-up", "PROP_DEICE=2", 8, false},
  {"Propeller 1 de-ice heater", "PROP_DEICE1", 8, false},
  {"Propeller 2 de-ice heater", "PROP_DEICE2", 8, false},
  {"Ice detector", "ICE_DET", 8, false},
  {"Engine 1 intake adapter heater", "ENG_ADPT1", 8, false},
  {"Engine 2 intake adapter heater", "ENG_ADPT2", 8, false},
  {"Pitot heat 1", "PITOT1", 8, false},
  {"Pitot heat 2", "PITOT2", 8, false},
  {"Pitot heat standby", "PITOT_STBY", 8, false},
  {"Windshield overheat", "WSHLD_HOT", 8, false},
  {"Windshield heat controller", "WSHLD_CTRL", 8, false},
  {"Side window overheat", "SIDE_WDO_HOT", 8, false},
  {"Wiper selector", "WIPER_SEL", 8, false},
  {"Display data (IOP)", "IOP", 9, false},
  {"Flight data recorder", "FDR", 9, false},
  {"Cockpit voice recorder", "CVR", 9, false},
  {"Emergency locator transmitter", "ELT", 9, false},
  {"PFD 1 monitor (CHECK PFD)", "CHECK_PFD1", 9, false},
  {"PFD 2 monitor (CHECK PFD)", "CHECK_PFD2", 9, false},
  {"Engine display monitor (CHECK ED)", "CHECK_ED", 9, false},
  {"Display overheat", "HOT_DISPLAYS", 9, false},
  {"Display cooling fans", "FANS_FAIL", 9, false},
  {"PFD 1 display unit", "PFD1", 9, false},
  {"PFD 2 display unit", "PFD2", 9, false},
  {"MFD 1 display unit", "MFD1", 9, false},
  {"MFD 2 display unit", "MFD2", 9, false},
  {"Engine display unit", "ED", 9, false},
  {"ARCDU 1 (radio / audio control)", "ARCDU1", 9, false},
  {"ARCDU 2 (radio / audio control)", "ARCDU2", 9, false},
  {"ARCDU 1 configuration", "ARCDU1_CONF", 9, false},
  {"ARCDU 2 configuration", "ARCDU2_CONF", 9, false},
  {"Hand microphone key stuck", "MIC_STUCK", 9, false},
  {"Satellite time of the clocks lost", "CLK_GPS", 9, false},
  {"IOP 1 (input / output processor)", "IOP1", 9, false},
  {"Both warning tone generators", "WTG1+WTG2", 9, false},
  {"IOP 2 (input / output processor)", "IOP2", 9, false},
  {"IOM 1 (input / output module)", "IOM1", 9, false},
  {"IOM 2 (input / output module)", "IOM2", 9, false},
  {"Warning tone generator 1", "WTG1", 9, false},
  {"Warning tone generator 2", "WTG2", 9, false},
  {"PFD 1 overheat", "HOT_PFD1", 9, false},
  {"PFD 2 overheat", "HOT_PFD2", 9, false},
  {"MFD 1 overheat", "HOT_MFD1", 9, false},
  {"MFD 2 overheat", "HOT_MFD2", 9, false},
  {"Engine display overheat", "HOT_ED", 9, false},
  {"PFD 1 data link", "PFD1_LINK", 9, false},
  {"PFD 2 data link", "PFD2_LINK", 9, false},
  {"MFD 1 data link", "MFD1_LINK", 9, false},
  {"MFD 2 data link", "MFD2_LINK", 9, false},
  {"Main gear downlock (use alternate pump)", "GEAR_DNLOCK", 10, false},
  {"Gear does not retract", "GEAR_RETRACT", 10, false},
  {"Nose gear does not extend", "GEAR_STUCK=1", 10, false},
  {"Nose gear stuck until recycled", "GEAR_STUCK=9", 10, false},
  {"Left main gear does not extend", "GEAR_STUCK=2", 10, false},
  {"Right main gear does not extend", "GEAR_STUCK=4", 10, false},
  {"No landing gear extends", "GEAR_STUCK=7", 10, false},
  {"Main gear door open", "GEAR_DOOR", 10, false},
  {"Main gear door open with flaps out", "GEAR_DOOR=2", 10, false},
  {"Nose gear door open", "GEAR_DOOR=3", 10, false},
  {"Nose gear down-lock sensor", "GEAR_IND_N", 10, false},
  {"Left gear down-lock sensor", "GEAR_IND_L", 10, false},
  {"Right gear down-lock sensor", "GEAR_IND_R", 10, false},
  {"Weight-on-wheels stuck on ground", "WOW", 10, false},
  {"Nose-wheel steering", "NWS", 10, false},
  {"Nose-wheel steering out of step", "NWS=2", 10, false},
  {"Nose-wheel steering valve stays open", "NWS=3", 10, false},
  {"Anti-skid", "ANTISKID", 10, false},
  {"Inboard anti-skid", "INBD_ANTI_SKID", 10, false},
  {"Outboard anti-skid", "OUTBD_ANTI_SKID", 10, false},
  {"Left brake", "TOGGLE_LEFT_BRAKE_FAILURE", 10, true},
  {"Right brake", "TOGGLE_RIGHT_BRAKE_FAILURE", 10, true},
  {"AHRS 1 (attitude + heading)", "ATT_FAIL_1+HDG_FAIL_1", 11, false},
  {"AHRS 2 (attitude + heading)", "ATT_FAIL_2+HDG_FAIL_2", 11, false},
  {"AHRS 1 flux valve", "FLUX_1", 11, false},
  {"AHRS 2 flux valve", "FLUX_2", 11, false},
  {"ADC 1 (airspeed + altitude)", "IAS_FAIL_1+ALT_FAIL_1", 11, false},
  {"ADC 2 (airspeed + altitude)", "IAS_FAIL_2+ALT_FAIL_2", 11, false},
  {"Bird strike on the right probes", "PITOT_STRIKE", 11, false},
  {"Heading comparator (HDG MISMATCH)", "HDG_MISMATCH", 11, false},
  {"Pitot blockage", "TOGGLE_PITOT_BLOCKAGE", 11, true},
  {"Static port blockage", "TOGGLE_STATIC_PORT_BLOCKAGE", 11, true},
  {"TCAS", "TCAS_FAIL", 11, false},
  {"Transponder 1", "XPDR1", 11, false},
  {"Transponder 2", "XPDR2", 11, false},
  {"Weather radar", "WXR", 11, false},
  {"Weather radar hung", "WXR=2", 11, false},
  {"EGPWS", "GPWS", 11, false},
  {"Radio altimeter flag", "RA_FAIL", 11, false},
  {"Airspeed comparator (IAS MISMATCH)", "IAS_MISMATCH", 11, false},
  {"Altitude comparator (ALT MISMATCH)", "ALT_MISMATCH", 11, false},
  {"Radio altimeter comparator", "RA_MISMATCH", 11, false},
  {"Pitch comparator (PITCH MISMATCH)", "PITCH_MISMATCH", 11, false},
  {"Roll comparator (ROLL MISMATCH)", "ROLL_MISMATCH", 11, false},
  {"Standby instrument (ISI)", "ESID", 11, false},
  {"APU protective shutdown", "APU_SHUTDOWN", 12, false},
  {"APU starter stays engaged", "APU_STARTER", 12, false},
  {"APU start (no light-off)", "APU_START", 12, false},
  {"APU generator", "APU_GEN", 12, false},
  {"APU generator overheat", "APU_GEN_OHT", 12, false},
  {"APU bleed hot", "APU_BLEED_HOT", 12, false},
  {"APU fire bottle pressure low", "APU_BTL_LOW", 12, false},
  {"Airstair door unlocked", "FUSELAGE_DOORS", 13, false},
  {"Airstair door does not open", "AIRSTAIR_SOV", 13, false},
  {"Aft passenger door unlocked", "DOOR_AFT_PAX", 13, false},
  {"Aft baggage door unlocked", "DOOR_AFT_BAGG", 13, false},
  {"Forward baggage door unlocked", "DOOR_FWD_BAGG", 13, false},
  {"Forward emergency exit unlocked", "DOOR_EMER_EXIT", 13, false},
  {"Aft service door unlocked", "DOOR_SVC_AFT", 13, false},
  {"Internal baggage door unlocked", "INTERNAL_BAGG_DOOR", 13, false},
  {"Door position data lost", "DOOR_DATA", 13, false},
  {"PEC 1 fault", "PEC1", 14, false},
  {"PEC 2 fault", "PEC2", 14, false},
  {"PEC 1 total loss, propeller feathers", "PEC1=2", 14, false},
  {"PEC 2 total loss, propeller feathers", "PEC2=2", 14, false},
  {"Propeller 1 overspeed", "PROP_OVSPD1=2", 14, false},
  {"Propeller 2 overspeed", "PROP_OVSPD2=2", 14, false},
  {"Propeller 1 uncommanded feather", "PROP_FTHR1", 14, false},
  {"Propeller 2 uncommanded feather", "PROP_FTHR2", 14, false},
  {"Propeller 1 goes coarse, protection acts", "PROP_FTHR1=2", 14, false},
  {"Propeller 2 goes coarse, protection acts", "PROP_FTHR2=2", 14, false},
  {"Overspeed governor 1 (ground test)", "OSG1", 14, false},
  {"Overspeed governor 2 (ground test)", "OSG2", 14, false},
  {"Engine 1 flame-out", "ENG_FLAMEOUT1", 15, false},
  {"Engine 2 flame-out", "ENG_FLAMEOUT2", 15, false},
  {"FADEC 1 fault", "FADEC1", 15, false},
  {"FADEC 2 fault", "FADEC2", 15, false},
  {"FADEC 1 total loss", "FADEC_TOTAL1", 15, false},
  {"FADEC 2 total loss", "FADEC_TOTAL2", 15, false},
  {"FADEC 1 total loss, engine stays at idle", "FADEC_TOTAL1=2", 15, false},
  {"FADEC 2 total loss, engine stays at idle", "FADEC_TOTAL2=2", 15, false},
  {"Engine 1 hot start", "START_HOT1", 15, false},
  {"Engine 2 hot start", "START_HOT2", 15, false},
  {"Engine 1 hung start", "START_HUNG1", 15, false},
  {"Engine 2 hung start", "START_HUNG2", 15, false},
  {"Engine 1 no light-off", "START_NOLIGHT1", 15, false},
  {"Engine 2 no light-off", "START_NOLIGHT2", 15, false},
  {"Starter 1 does not cut out", "START_NO_CUTOUT1", 15, false},
  {"Engine SELECT light stays on", "START_SELECT", 15, false},
  {"Starter 2 does not cut out", "START_NO_CUTOUT2", 15, false},
  {"Powerplant 1 maintenance fault", "PWRPLANT1", 15, false},
  {"Powerplant 2 maintenance fault", "PWRPLANT2", 15, false},
  {"Starter 1 inoperative", "STARTER1", 15, false},
  {"Starter 2 inoperative", "STARTER2", 15, false},
  {"Engine 1 oil leak", "OIL_LEAK1", 15, false},
  {"Engine 2 oil leak", "OIL_LEAK2", 15, false},
  {"Engine 1 oil pressure low", "OIL_PRESS_LOW1", 15, false},
  {"Engine 2 oil pressure low", "OIL_PRESS_LOW2", 15, false},
  {"Engine 1 oil pressure high", "OIL_PRESS_HIGH1", 15, false},
  {"Engine 2 oil pressure high", "OIL_PRESS_HIGH2", 15, false},
  {"Engine 1 oil temperature high", "OIL_TEMP_HIGH1", 15, false},
  {"Engine 2 oil temperature high", "OIL_TEMP_HIGH2", 15, false},
  {"Engine 1 oil pressure reading lost", "OILP_IND1", 15, false},
  {"Engine 2 oil pressure reading lost", "OILP_IND2", 15, false},
  {"Engine 1 bleed-off valve stays open", "HBOV1", 15, false},
  {"Engine 2 bleed-off valve stays open", "HBOV2", 15, false},
};
const int kFailN = (int)(sizeof kFail / sizeof kFail[0]);
constexpr int FAIL_MAX = 320;
static_assert(sizeof kFail / sizeof kFail[0] <= FAIL_MAX, "failure list too long");

struct FailCue { const char *key; bool ind; const char *cue; };
static const FailCue kCue[] = {
  {"BLEED1_HOT", false, "#1 BLEED HOT, bleed valve closes; reset: BLEED 1 off"},
  {"BLEED2_HOT", false, "#2 BLEED HOT, bleed valve closes; reset: BLEED 2 off"},
  {"BLEED1_HOT_LT", false, "#1 BLEED HOT for moments at low power in flight, the air stays on"},
  {"BLEED2_HOT_LT", false, "#2 BLEED HOT for moments at low power in flight, the air stays on"},
  {"CAB_T_IND", false, "gauge at CABIN 9 C above the attendant's panel"},
  {"PACK_HOT_CAB", false, "CABIN PACK HOT, the pack stops; pack switch OFF"},
  {"PACK_HOT_FD", false, "FLT COMPT PACK HOT, the pack stops; switch OFF"},
  {"DUCT_HOT_CAB", false, "CABIN DUCT HOT, hot air in the cabin; pack OFF"},
  {"DUCT_HOT_FD", false, "FLT COMPT DUCT HOT, hot air; pack OFF"},
  {"PRESS", false, "CABIN ALT FAULT, AUTO frozen: use MAN"},
  {"AFT_SAFETY", false, "MAN INCR: the forward valve holds 6.25 psi, not 5.8"},
  {"DOOR_DATA", false, "INVALID DATA on the DOORS page"},
  {"CLK_GPS", false, "INT in place of GPS, the clocks run on by themselves"},
  {"HBOV1", false, "torque split of up to 4 % at low power, ITT a little up"},
  {"HBOV2", false, "torque split of up to 4 % at low power, ITT a little up"},
  {"DEPRESS", false, "cabin climbs: CABIN PRESS above 9,800 ft"},
  {"CAB_IND", false, "cabin altitude, rate and diff read zero"},
  {"OXY_LEAK", false, "crew oxygen pressure falls ~220 psi a minute"},
  {"OXY_OVERPRESS", false, "oxygen vents overboard, discharge disc gone"},
  {"OXY_VALVE", false, "no oxygen, line indicators red; gauge stays"},
  {"AVX_FAN1", false, "standby fan runs; recorded by the CDS only"},
  {"NVS", false, "NVS INOP on the attendant panel"},
  {"AVIONICS_FANS", false, "FANS FAIL; HOT DISPLAYS after ~10 min"},
  {"WSHLD_CRACK", false, "keep diff below 3 psi or the cabin leaks"},
  {"AFCS_FAIL", false, "AP and YD drop, AFCS FAIL on the FMA"},
  {"AFCS_CTRL_INOP", false, "FGCP keys dead, AFCS CONTROLLER INOP"},
  {"L_FD_FAIL", false, "L FD, bars gone on PFD 1; HSI SEL reverts"},
  {"R_FD_FAIL", false, "R FD, bars gone on PFD 2; HSI SEL reverts"},
  {"AP_PITCH_TRIM_FAIL", false, "AP PITCH TRIM FAIL, no AP trim offload"},
  {"AUTO_TRIM_FAIL", false, "AUTO TRIM FAIL, no flap trim compensation"},
  {"CAT2_FAIL", false, "CAT 2 FAIL on the FMA with LOC captured"},
  {"YD_NOT_CENTERED", false, "YD NOT CENTERED on both PFDs"},
  {"DC_GEN1", false, "#1 DC GEN; reset: DC GEN 1 off, then on"},
  {"DC_GEN2", false, "#2 DC GEN; reset: DC GEN 2 off, then on"},
  {"DC_GEN_HOT1", false, "#1 DC GEN HOT caution"},
  {"DC_GEN_HOT2", false, "#2 DC GEN HOT caution"},
  {"AC_GEN1", false, "#1 AC GEN, the other generator feeds both"},
  {"AC_GEN2", false, "#2 AC GEN, the other generator feeds both"},
  {"AC_GEN_HOT1", false, "#1 AC GEN HOT caution"},
  {"AC_GEN_HOT2", false, "#2 AC GEN HOT caution"},
  {"TRU_L", false, "L TRU, the right TRU takes the SEC bus"},
  {"TRU_R", false, "R TRU, the left TRU takes the SEC bus"},
  {"TRU_HOT_L", false, "L TRU HOT caution"},
  {"TRU_HOT_R", false, "R TRU HOT caution"},
  {"L_MAIN_BUS", false, "DC BUS; #1 DC GEN, AUX and STBY BATTERY after 5 s; BUS FAULT RESET"},
  {"R_MAIN_BUS", false, "DC BUS; #2 DC GEN, MAIN BATTERY after 5 s; BUS FAULT RESET"},
  {"L_MAIN_OPEN", false, "left main services lost, DC GEN 1 load 0, AUX BATT load negative; DC GEN 1 off"},
  {"R_MAIN_OPEN", false, "right main services lost, DC GEN 2 load 0, MAIN BATT load negative; DC GEN 2 off"},
  {"L_SEC_BUS", false, "L TRU at once, left SEC bus dead; SEC tie lost after 7 s"},
  {"R_SEC_BUS", false, "R TRU at once, right SEC bus dead; SEC tie lost after 7 s"},
  {"L_AC_BUS", false, "L AC BUS, left AC variable loads lost"},
  {"R_AC_BUS", false, "R AC BUS, right AC variable loads lost"},
  {"BATT_HOT_MAIN", false, "MAIN BAT HOT after ~4 min; disconnect it"},
  {"BATT_HOT_AUX", false, "AUX BAT HOT after ~4 min; disconnect it"},
  {"BATT_HOT_STBY", false, "STBY BAT HOT after ~4 min; disconnect it"},
  {"GPU_LOW", false, "DC EXT trips off line; reset: DC EXT PWR"},
  {"GPU_AC", false, "AC unit not accepted; AC EXT PWR stays without effect"},
  {"L_ESS_BUS", false, "DC BUS, left essential services lost (ARCDU 1, VHF 1)"},
  {"R_ESS_BUS", false, "DC BUS, right essential services lost"},
  {"CB_FLAPS_CONT", false, "FLAPS CONT trips: flaps stop; one reset"},
  {"CB_GPWS", false, "GPWS breaker trips: GPWS lost"},
  {"CB_ISI", false, "ISI breaker trips: standby instrument dark"},
  {"CB_VHF1", false, "VHF COMM 1 breaker trips: no VHF 1 audio"},
  {"CB_PFD1", false, "PFD 1 breaker trips: PFD 1 dark"},
  {"CB_TRU_L", false, "L TRU breaker trips: L TRU caution"},
  {"CB_AUX_PUMP1", false, "TANK 1 AUX PUMP breaker trips: pump stops"},
  {"ENG1_FIRE", false, "ENGINE 1 FIRE, out after one bottle"},
  {"ENG2_FIRE", false, "ENGINE 2 FIRE, out after one bottle"},
  {"ENG1_FIRE_PERSIST", false, "ENGINE 1 FIRE, the first bottle is not enough"},
  {"ENG2_FIRE_PERSIST", false, "ENGINE 2 FIRE, the first bottle is not enough"},
  {"APU_FIRE", false, "APU FIRE, APU stops, bottle fires itself"},
  {"APU_FIRE=2", false, "BTL ARM and FIRE stay lit: press EXTG"},
  {"FIRE_LOOP1", false, "ENG 1 FAULT A + CHECK FIRE DET; loop B detects"},
  {"FIRE_LOOP2", false, "ENG 2 FAULT A + CHECK FIRE DET; loop B detects"},
  {"FIRE_LOOP1B", false, "ENG 1 FAULT B + CHECK FIRE DET; loop A detects"},
  {"FIRE_LOOP2B", false, "ENG 2 FAULT B + CHECK FIRE DET; loop A detects"},
  {"BTL_LOW_FWD", false, "BTL LOW + CHECK FIRE DET; FWD bottle is empty"},
  {"BTL_LOW_AFT", false, "BTL LOW + CHECK FIRE DET; AFT bottle is empty"},
  {"SMOKE_FWD", false, "SMOKE + BAGGAGE FWD SMOKE; EXTG clears it"},
  {"SMOKE_AFT", false, "SMOKE + BAGGAGE AFT SMOKE; EXTG clears it"},
  {"SMOKE_LAV", false, "cabin call lights flash red + chime; no light in front"},
  {"SMOKE_AIRCOND", false, "cabin + flight deck smoke: bleed, pack or fan"},
  {"SMOKE_ELEC", false, "smoke in the flight deck; gens + batteries off"},
  {"PITCH_JAM", false, "elevator frozen (manual flight); PITCH DISC"},
  {"RUD_JAM", false, "pedals stay where they are; roll control, tiller and power for the direction"},
  {"ROLL_JAM", false, "ailerons frozen (manual flight); ROLL DISC"},
  {"RUD_ACT1", false, "PUSH OFF legend on rudder 1"},
  {"RUD_ACT2", false, "PUSH OFF legend on rudder 2"},
  {"SPLR_JAM1", false, "left inboard panel comes up, aircraft rolls left, SPLR 1 PUSH OFF lit"},
  {"SPLR_JAM2", false, "left outboard panel comes up, aircraft rolls left, SPLR 2 PUSH OFF lit"},
  {"SPLR_CABLE", false, "spoilers do not follow the wheel, ROLL SPLR HYD cautions; SPLR 1 + 2 PUSH OFF"},
  {"PITOT_STRIKE", false, "no speed and altitude anywhere; PITOT STATIC ISOLATION: PFD 1 is back"},
  {"SPLR_OUTBD_LOCK", false, "SPLR OUTBD above 185 kt or below 150 kt"},
  {"ROLL_SPLR_INBD_GND", false, "ROLL SPLR INBD GND, half the lift dump"},
  {"ROLL_SPLR_OUTBD_GND", false, "ROLL SPLR OUTBD GND, half the lift dump"},
  {"FLAP_DRIVE", false, "FLAP DRIVE, the flaps stay where they are"},
  {"RUD_CTRL", false, "RUD CTRL, full rudder at any speed: 200 KIAS"},
  {"PITCH_TRIM", false, "PITCH TRIM, trim inoperative, pointer full NU"},
  {"ELEVATOR_FEEL", true, "ELEVATOR FEEL caution"},
  {"STALL1_SYST_FAIL", false, "#1 STALL SYST FAIL + PUSHER SYST FAIL, no pusher"},
  {"STALL2_SYST_FAIL", false, "#2 STALL SYST FAIL + PUSHER SYST FAIL, no pusher"},
  {"SHAKER1", false, "PUSHER SYST FAIL; #1 STALL SYST FAIL 30 s after landing"},
  {"SHAKER2", false, "PUSHER SYST FAIL; #2 STALL SYST FAIL 30 s after landing"},
  {"AOA_VANE1", false, "PUSHER SYST FAIL once the two vanes differ"},
  {"AOA_VANE2", false, "PUSHER SYST FAIL once the two vanes differ"},
  {"PUSHER_SYST_FAIL", false, "PUSHER SYST FAIL, no stick pusher"},
  {"PUSHER_SYST_FAIL=2", false, "PUSHER SYST FAIL until both STALL WARN breakers are reset"},
  {"AUX_PUMP1", false, "no TANK 1 AUX PUMP back-up feed"},
  {"AUX_PUMP2", false, "no TANK 2 AUX PUMP back-up feed"},
  {"ENG_FUEL_PUMP1=2", false, "#1 ENG FUEL PRESS, engine starves: AUX PUMP 1"},
  {"ENG_FUEL_PUMP1", false, "#1 ENG FUEL PRESS: AUX PUMP 1 puts it out"},
  {"ENG_FUEL_PUMP2=2", false, "#2 ENG FUEL PRESS, engine starves: AUX PUMP 2"},
  {"ENG_FUEL_PUMP2", false, "#2 ENG FUEL PRESS: AUX PUMP 2 puts it out"},
  {"FUEL_LEAK_L", false, "left tank loses ~30 kg a minute"},
  {"FUEL_LEAK_R", false, "right tank loses ~30 kg a minute"},
  {"FUEL_FLTR1", false, "#1 FUEL FLTR BYPASS caution"},
  {"FUEL_FLTR2", false, "#2 FUEL FLTR BYPASS caution"},
  {"XFER_VALVE", false, "no fuel transfer, MFD shows the valve failed"},
  {"FUEL_FLTR1=2", false, "#1 FUEL FLTR BYPASS, FF / ITT / NH erratic"},
  {"FUEL_FLTR2=2", false, "#2 FUEL FLTR BYPASS, FF / ITT / NH erratic"},
  {"FUEL_QTY1", false, "tank 1 quantity dashed, no [BALANCE]"},
  {"FUEL_QTY2", false, "tank 2 quantity dashed, no [BALANCE]"},
  {"RFL_HLS1", false, "PRECHECK has no effect, a full tank spills from the vent"},
  {"RFL_HLS2", false, "PRECHECK has no effect, a full tank spills from the vent"},
  {"RFL_SOV1", false, "REFUEL SHUTOFF 1 stays on: fill tank 1 by gravity"},
  {"RFL_SOV2", false, "REFUEL SHUTOFF 2 stays on: fill tank 2 by gravity"},
  {"FUEL_HTR1", false, "ED fuel temp 1 above 71 C: TANK AUX PUMP 1 on"},
  {"FUEL_HTR2", false, "ED fuel temp 2 above 71 C: TANK AUX PUMP 2 on"},
  {"HYD1_LEAK", false, "#1 quantity falls, #1 HYD ISO VLV, then pressure"},
  {"HYD2_LEAK", false, "#2 quantity falls, #2 HYD ISO VLV, then pressure"},
  {"HYD3_LEAK", false, "#3 quantity falls, #3 STBY HYD PUMP"},
  {"EDP1", false, "#1 ENG HYD PUMP, the standby pump backs it up"},
  {"EDP2", false, "#2 ENG HYD PUMP, the PTU backs it up"},
  {"HYD3_PUMP", false, "#3 STBY HYD PUMP caution"},
  {"STBY_PUMP_HOT", false, "#1 STBY HYD PUMP HOT once the pump has run"},
  {"PTU", false, "PTU CNTRL FAIL when the PTU is commanded"},
  {"HYD1_HOT", false, "#1 HYD FLUID HOT after ~2 min"},
  {"HYD2_HOT", false, "#2 HYD FLUID HOT after ~2 min"},
  {"HYD1_HOT=2", false, "#1 HYD FLUID HOT, then the firewall SOV closes"},
  {"HYD2_HOT=2", false, "#2 HYD FLUID HOT, then the firewall SOV closes"},
  {"DEICE_LEAK1", false, "DEICE PRESS with boots on: BOOT AIR ISO"},
  {"DEICE_LEAK2", false, "DEICE PRESS with boots on: BOOT AIR ISO"},
  {"DEICE_LEAK1=2", false, "DEICE PRESS with boots on, gone after 10 s of MANUAL"},
  {"BOOT_L=1", false, "one boot light stays dark, DEICE PRESS 18 psi"},
  {"BOOT_R=4", false, "one boot light stays dark, DEICE PRESS 18 psi"},
  {"BOOT_L=7", false, "intake boot light dark: ENGINE INTAKE 1 open"},
  {"BOOT_R=7", false, "intake boot light dark: ENGINE INTAKE 2 open"},
  {"DEICE_TIMER", false, "DEICE TIMER, SLOW / FAST stop: use MANUAL"},
  {"PROP_DEICE", false, "PROP DEICE, no propeller heat"},
  {"PROP_DEICE=2", false, "PROP DEICE; reset: PROP DEICE off, then on"},
  {"PROP_DEICE1", false, "PROP DEICE in flight, prop 1 not heated"},
  {"PROP_DEICE2", false, "PROP DEICE in flight, prop 2 not heated"},
  {"ICE_DET", false, "ICE DETECT FAIL, no ICE DETECTED"},
  {"ENG_ADPT1", false, "ENG ADPT HEAT 1 (intake open, cold)"},
  {"ENG_ADPT2", false, "ENG ADPT HEAT 2 (intake open, cold)"},
  {"PITOT1", false, "PITOT HEAT 1 caution"},
  {"PITOT2", false, "PITOT HEAT 2 caution"},
  {"PITOT_STBY", false, "PITOT HEAT STBY caution"},
  {"WSHLD_HOT", false, "WSHLD HOT, heat cuts out at NORM"},
  {"WSHLD_CTRL", false, "WSHLD CTRL, no windshield heat"},
  {"SIDE_WDO_HOT", false, "SIDE WDO HOT caution"},
  {"IOP", false, "MFD system pages lose their data"},
  {"FDR", false, "FLT DATA RECORDER caution, nothing recorded"},
  {"CVR", false, "Voice recorder STATUS light stays on, test without a tone"},
  {"ELT", false, "Does not transmit; held at RESET & TEST its light gives short flashes"},
  {"CHECK_PFD1", false, "CHECK PFD 1 on the captain's PFD"},
  {"CHECK_PFD2", false, "CHECK PFD 2 on the first officer's PFD"},
  {"CHECK_ED", false, "CHECK ED on the engine display"},
  {"HOT_DISPLAYS", true, "HOT DISPLAYS on the ED (AVIONICS on ground)"},
  {"FANS_FAIL", true, "FANS FAIL on the ED (AVIONICS on ground)"},
  {"PFD1", false, "PFD 1 blank; select PFD on the MFD 1 switch"},
  {"PFD2", false, "PFD 2 blank; select PFD on the MFD 2 switch"},
  {"MFD1", false, "MFD 1 blank; MFD 2 shows the composite page"},
  {"MFD2", false, "MFD 2 blank; MFD 1 shows the composite page"},
  {"ED", false, "ED blank; select ENG on an MFD switch"},
  {"ARCDU1", false, "ARCDU 1 blank; tune from ARCDU 2"},
  {"ARCDU2", false, "ARCDU 2 blank; tune from ARCDU 1"},
  {"ARCDU1_CONF", false, "BAD CONF on ARCDU 1: switch it OFF and ON"},
  {"ARCDU2_CONF", false, "BAD CONF on ARCDU 2: switch it OFF and ON"},
  {"MIC_STUCK", false, "Tx on the copilot's radio, cut off after 3 minutes"},
  {"IOP1", false, "IOP 1 FAIL on the ED (AVIONICS on ground)"},
  {"WTG1+WTG2", false, "WTGS FAIL on the ED; no aural alerts"},
  {"GEAR_DNLOCK", false, "alternate extension: 6 pump strokes to lock"},
  {"GEAR_RETRACT", false, "legs stay down, amber gear lights"},
  {"GEAR_STUCK=1", false, "nose red, door open, also on alternate"},
  {"GEAR_STUCK=9", false, "nose red; reset, gear UP, then DOWN"},
  {"GEAR_STUCK=2", false, "left red, door open, also on alternate"},
  {"GEAR_STUCK=4", false, "right red, door open, also on alternate"},
  {"GEAR_STUCK=7", false, "three reds, also on alternate"},
  {"GEAR_DOOR", false, "L DOOR amber, gear up or down"},
  {"GEAR_DOOR=2", false, "L DOOR amber until the flaps are at 0"},
  {"GEAR_DOOR=3", false, "N DOOR amber, gear up or down"},
  {"GEAR_IND_N", false, "nose green light out, amber on"},
  {"GEAR_IND_L", false, "left green light out, amber on"},
  {"GEAR_IND_R", false, "right green light out, amber on"},
  {"WOW", false, "WT ON WHEELS, the gear will not retract"},
  {"NWS", false, "NOSE STEERING, no steering"},
  {"NWS=2", false, "NOSE STEERING until the hand control is moved and centred"},
  {"NWS=3", false, "NOSE STEERING with the STEERING switch at OFF"},
  {"ANTISKID", false, "INBD and OUTBD ANTI SKID, wheels lock on hard braking"},
  {"INBD_ANTI_SKID", false, "INBD ANTI SKID, inboard wheels lock on hard braking"},
  {"OUTBD_ANTI_SKID", false, "OUTBD ANTI SKID, outboard wheels lock on hard braking"},
  {"TOGGLE_LEFT_BRAKE_FAILURE", false, "MSFS brake failure"},
  {"TOGGLE_RIGHT_BRAKE_FAILURE", false, "MSFS brake failure"},
  {"ATT_FAIL_1+HDG_FAIL_1", false, "ATT and HDG flags; ATT/HDG SOURCE"},
  {"ATT_FAIL_2+HDG_FAIL_2", false, "ATT and HDG flags; ATT/HDG SOURCE"},
  {"FLUX_1", false, "HDG flag, SLAVE light; DG key, set the heading with SLEW"},
  {"FLUX_2", false, "HDG flag, SLAVE light; DG key, set the heading with SLEW"},
  {"IAS_FAIL_1+ALT_FAIL_1", false, "IAS and ALT flags, flight control cautions; ADC SOURCE"},
  {"IAS_FAIL_2+ALT_FAIL_2", false, "IAS and ALT flags, flight control cautions; ADC SOURCE"},
  {"HDG_MISMATCH", false, "one AHRS drifts 10 deg: HDG MISMATCH; compare, ATT/HDG SOURCE"},
  {"TOGGLE_PITOT_BLOCKAGE", false, "MSFS pitot blockage"},
  {"ESID", false, "standby instrument blank"},
  {"TOGGLE_STATIC_PORT_BLOCKAGE", false, "MSFS static port blockage"},
  {"TCAS_FAIL", false, "TCAS FAIL, no traffic or advisories"},
  {"XPDR1", false, "TCAS FAIL, red FAIL at ATC1: select ATC2"},
  {"XPDR2", false, "TCAS FAIL, red FAIL at ATC2: select ATC1"},
  {"WXR", false, "WX FAIL on the MFD, no radar picture"},
  {"WXR=2", false, "WX FAIL until the radar was OFF for 10 s"},
  {"GPWS", false, "GPWS caution, no EGPWS alerts"},
  {"RA_FAIL", false, "RA flag on both PFDs, GPWS caution, no GPWS alerts"},
  {"IAS_MISMATCH", false, "one ADC reads low: IAS MISMATCH, flight control cautions; ADC SOURCE"},
  {"ALT_MISMATCH", false, "one ADC reads 300 ft high: ALT MISMATCH; compare, ADC SOURCE"},
  {"RA_MISMATCH", false, "RAD ALT MISMATCH and a yellow RA on the PFDs, during DUAL FD only"},
  {"PITCH_MISMATCH", false, "one AHRS wrong in pitch: PITCH MISMATCH; ATT/HDG SOURCE"},
  {"ROLL_MISMATCH", false, "one AHRS wrong in roll: ROLL MISMATCH; ATT/HDG SOURCE"},
  {"APU_SHUTDOWN", false, "APU stops, FAIL; reset: APU PWR off"},
  {"APU_STARTER", false, "APU STARTER light stays on"},
  {"APU_START", false, "start hangs, APU FAIL after 60 s"},
  {"APU_GEN", false, "APU GEN WARN, the generator stays off line"},
  {"APU_GEN_OHT", false, "APU GEN OHT, the APU shuts down"},
  {"APU_BLEED_HOT", false, "both PACK HOT cautions on APU bleed"},
  {"APU_BTL_LOW", false, "APU BTL LOW + CHECK FIRE DET; bottle is empty"},
  {"AIRSTAIR_SOV", false, "airstair stays shut; pull AIRSTAIR DOOR SOV (E1) or power off"},
  {"FUSELAGE_DOORS", false, "FUSELAGE DOORS, airstair on the DOORS page; secure on the ground"},
  {"DOOR_AFT_PAX", false, "FUSELAGE DOORS, aft passenger door on the DOORS page"},
  {"DOOR_AFT_BAGG", false, "FUSELAGE DOORS, aft baggage door on the DOORS page"},
  {"DOOR_FWD_BAGG", false, "FUSELAGE DOORS, forward baggage door on the DOORS page"},
  {"DOOR_EMER_EXIT", false, "FUSELAGE DOORS, emergency exit on the DOORS page"},
  {"DOOR_SVC_AFT", false, "FUSELAGE DOORS, service door on the DOORS page"},
  {"INTERNAL_BAGG_DOOR", false, "INTERNAL BAGG DOOR; secure it (Ground Services & Panel States), also in flight"},
  {"PEC1", false, "#1 PEC, overspeed governor, no autofeather"},
  {"PEC2", false, "#2 PEC, overspeed governor, no autofeather"},
  {"PEC1=2", false, "#1 PEC, the propeller feathers"},
  {"PEC2=2", false, "#2 PEC, the propeller feathers"},
  {"PROP_OVSPD1=2", false, "#1 PEC, the condition lever will not feather"},
  {"PROP_OVSPD2=2", false, "#2 PEC, the condition lever will not feather"},
  {"PROP_FTHR1", false, "prop 1 feathers, #1 AC GEN drops off"},
  {"PROP_FTHR2", false, "prop 2 feathers, #2 AC GEN drops off"},
  {"PROP_FTHR1=2", false, "NP 1 falls below 816, then #1 PEC and about 1070 rpm"},
  {"PROP_FTHR2=2", false, "NP 2 falls below 816, then #2 PEC and about 1070 rpm"},
  {"OSG1", false, "OSG ground test FAIL, POWERPLANT, #1 PEC"},
  {"OSG2", false, "OSG ground test FAIL, POWERPLANT, #2 PEC"},
  {"ENG_FLAMEOUT1", false, "fuel cut; relights (IGN NORM) once repaired"},
  {"ENG_FLAMEOUT2", false, "fuel cut; relights (IGN NORM) once repaired"},
  {"FADEC1", false, "#1 ENG FADEC, no torque governing"},
  {"FADEC2", false, "#2 ENG FADEC, no torque governing"},
  {"FADEC_TOTAL1", false, "#1 ENG FADEC FAIL, the engine shuts down"},
  {"FADEC_TOTAL2", false, "#2 ENG FADEC FAIL, the engine shuts down"},
  {"FADEC_TOTAL1=2", false, "#1 ENG FADEC FAIL, engine at FLT IDLE, on the ground DISC"},
  {"FADEC_TOTAL2=2", false, "#2 ENG FADEC FAIL, engine at FLT IDLE, on the ground DISC"},
  {"START_HOT1", false, "ITT runs away, FADEC cancels at 920 C"},
  {"START_HOT2", false, "ITT runs away, FADEC cancels at 920 C"},
  {"START_HUNG1", false, "NH hangs near 40 %, start cancelled at 70 s"},
  {"START_HUNG2", false, "NH hangs near 40 %, start cancelled at 70 s"},
  {"START_NOLIGHT1", false, "no ignition, start cancelled after 16 s"},
  {"START_NOLIGHT2", false, "no ignition, start cancelled after 16 s"},
  {"START_NO_CUTOUT1", false, "SELECT stays in, #1 DC GEN stays off line"},
  {"START_SELECT", false, "SELECT lit after the start: BUS FAULT RESET on the ground"},
  {"START_NO_CUTOUT2", false, "SELECT stays in, #2 DC GEN stays off line"},
  {"PWRPLANT1", false, "POWERPLANT advisory on the engine display"},
  {"PWRPLANT2", false, "POWERPLANT advisory on the engine display"},
  {"IOP2", false, "IOP 2 FAIL on the ED (AVIONICS on ground)"},
  {"IOM1", false, "IOM 1 FAIL on the ED (AVIONICS on ground)"},
  {"IOM2", false, "IOM 2 FAIL on the ED (AVIONICS on ground)"},
  {"WTG1", false, "WTG 1 FAIL on the ED; aurals from WTG 2"},
  {"WTG2", false, "WTG 2 FAIL on the ED; aurals from WTG 1"},
  {"HOT_PFD1", false, "HOT PFD 1 on the ED (AVIONICS on ground)"},
  {"HOT_PFD2", false, "HOT PFD 2 on the ED (AVIONICS on ground)"},
  {"HOT_MFD1", false, "HOT MFD 1 on the ED (AVIONICS on ground)"},
  {"HOT_MFD2", false, "HOT MFD 2 on the ED (AVIONICS on ground)"},
  {"HOT_ED", false, "HOT ED on the ED (AVIONICS on ground)"},
  {"PFD1_LINK", false, "PFD 1 LINK FAIL on the ED"},
  {"PFD2_LINK", false, "PFD 2 LINK FAIL on the ED"},
  {"MFD1_LINK", false, "MFD 1 LINK FAIL on the ED"},
  {"MFD2_LINK", false, "MFD 2 LINK FAIL on the ED"},
  {"ELEV_TRIM_SW=1", false, "trim runs NOSE UP; stop: ELEVATOR TRIM SHUT OFF"},
  {"ELEV_TRIM_SW=2", false, "trim runs NOSE DN; stop: ELEVATOR TRIM SHUT OFF"},
  {"ETRIM_IND", false, "pointer off scale NOSE DN, the trim itself works"},
  {"AIL_TRIM_RUNAWAY=1", false, "trims to the stop; hold the trim switch right"},
  {"AIL_TRIM_RUNAWAY=2", false, "trims to the stop; hold the trim switch left"},
  {"RUD_TRIM_RUNAWAY=1", false, "trims to the stop; hold the trim knob right"},
  {"RUD_TRIM_RUNAWAY=2", false, "trims to the stop; hold the trim knob left"},
  {"FLAP_DRIVE=2", false, "FLAP DRIVE, the flaps move at half speed"},
  {"FLAP_ASYM", false, "right flaps stay behind, FLAP DRIVE stops both"},
  {"WIPER_SEL", false, "the WIPER selector is dead; use ALTERNATE PILOT WIPER"},
  {"STARTER1", false, "the engine does not turn, no start"},
  {"STARTER2", false, "the engine does not turn, no start"},
  {"OIL_LEAK1", false, "pressure falls after ~1 min, seizes without oil"},
  {"OIL_LEAK2", false, "pressure falls after ~1 min, seizes without oil"},
  {"OIL_PRESS_LOW1", false, "52 psi, amber range"},
  {"OIL_PRESS_LOW2", false, "52 psi, amber range"},
  {"OIL_PRESS_HIGH1", false, "above 72 psi at power; reduce the torque"},
  {"OIL_PRESS_HIGH2", false, "above 72 psi at power; reduce the torque"},
  {"OIL_TEMP_HIGH1", false, "above 107 C at power; reduce the torque"},
  {"OIL_TEMP_HIGH2", false, "above 107 C at power; reduce the torque"},
  {"OILP_IND1", false, "dashes, no needle; no ENG OIL PRESS light: the engine is well"},
  {"OILP_IND2", false, "dashes, no needle; no ENG OIL PRESS light: the engine is well"},
};
static const int kCueN = (int)(sizeof kCue / sizeof kCue[0]);

// ---- state ------------------------------------------------------------------------------------------------------------------
static bool g_fail[FAIL_MAX];
static double g_rnd_at = -1;
static int g_rnd_pick = -1;
static unsigned g_seed = 0x9E3779B9u;
static unsigned rnd() { g_seed ^= g_seed << 13; g_seed ^= g_seed >> 17; g_seed ^= g_seed << 5; return g_seed; }

// armed failures: trigger, its value, the side of the value it started on (IAS / altitude pass), fire time,
// phase timer and ground / air seen since arming. Trigger / phase numbers are shared with the page (efb_pages2.cpp).
enum { FT_NONE, FT_IAS, FT_V1, FT_ALT, FT_TIME, FT_PHASE, FT_RANDOM, FT_N };
enum { PH_TO_ROLL, PH_LIFTOFF, PH_CLIMB, PH_CRUISE, PH_DESCENT, PH_APPROACH, PH_TOUCHDOWN, PH_N };
struct Arm { int trig; double val; int dir; double t_fire, tmr; bool seen_gnd, seen_air; };
static Arm g_arm[FAIL_MAX];

// hook L:var ids per item part (looked up once) with the value it sets; time all parts have read 0 (cleared by the aircraft)
struct Part { int id; double v; const char *name; int len; };
static Part g_part[FAIL_MAX][4];
static int g_nparts[FAIL_MAX];
static int g_cue[FAIL_MAX];
static double g_zero_t[FAIL_MAX];
static bool g_init = false;

static void parts_init() {
  if (g_init) return;
  g_init = true;
  for (int k = 0; k < kFailN; k++) {
    g_cue[k] = -1;
    for (int c = 0; c < kCueN; c++) if (!std::strcmp(kCue[c].key, kFail[k].key)) { g_cue[k] = c; break; }
    g_nparts[k] = 0;
    if (kFail[k].sim) continue;
    const char *p = kFail[k].key;
    while (*p && g_nparts[k] < 4) {
      Part &q = g_part[k][g_nparts[k]];
      char n[64]; int len = std::snprintf(n, sizeof n, "DH8D_FAIL_");
      q.name = p;
      while (*p && *p != '+' && *p != '=' && len < 62) n[len++] = *p++;
      n[len] = 0;
      q.len = (int)(p - q.name);
      q.v = 1;
      if (*p == '=') { p++; q.v = std::atof(p); while (*p && *p != '+') p++; }
      if (*p == '+') p++;
      q.id = dh8::lvar_id(n);
      g_nparts[k]++;
    }
  }
}
static bool same_hook(const Part &a, const Part &b) { return a.len == b.len && !std::strncmp(a.name, b.name, a.len); }

bool fail_is(int k) { return k >= 0 && k < kFailN && g_fail[k]; }
// every part = its own L:DH8D_FAIL_<name>; an L:var shared by several items (HYD1_HOT and HYD1_HOT=2) gets the highest value
// of the active ones
static void publish(int k) {
  parts_init();
  const FailItem &f = kFail[k];
  if (f.sim) { kev(f.key); return; }
  for (int a = 0; a < g_nparts[k]; a++) {
    const Part &q = g_part[k][a];
    if (q.id < 0) continue;
    double v = 0;
    for (int j = 0; j < kFailN; j++) {
      if (!g_fail[j]) continue;
      for (int b = 0; b < g_nparts[j]; b++) if (same_hook(q, g_part[j][b])) {
        const double w = g_part[j][b].v;
        if (q.len == 10 && !std::strncmp(q.name, "GEAR_STUCK", 10)) v = (int)v | (int)w;   // one bit per leg
        else if (w > v) v = w;
      }
    }
    dh8::lvar_set(q.id, v);
  }
}
void fail_set(int k, bool on) {
  if (k < 0 || k >= kFailN || g_fail[k] == on) return;
  g_fail[k] = on;
  g_zero_t[k] = 0;
  if (on) g_arm[k].trig = FT_NONE;       // an armed failure is used up once it is active
  publish(k);
  dh8::log("efb: failure %s %s", kFail[k].name, on ? "ON" : "repaired");
}
void fail_repair_all() {
  for (int k = 0; k < kFailN; k++) fail_set(k, false);
  g_rnd_at = -1; SX.maint_t = now();
  toast(T_OK, "All failures repaired");
}
static bool lock_on(int id) { return id < 2 ? PW.aupc[id] : id == 2 ? SX.flap_power : id == 3 ? SX.ptu_nopress : !cb_in(CB_HYD_PWR_XFER); }
static const int kLockN = 5;
int lock_count() { int n = 0; for (int i = 0; i < kLockN; i++) n += lock_on(i); return n; }
const LockItem *lock_get(int n, int *id) {
  static const LockItem K[kLockN + 2] = {
    {"Propeller 1 held at about 1070 rpm (#1 PEC)", "Condition lever 1 left START & FEATHER in flight while power lever 1 was too far forward",
     "By hand: both power levers to FLT IDLE, condition lever 1 to FUEL OFF, then start engine 1 again.",
     "Keep the power levers at FLT IDLE and move condition lever 1 to MIN / 850. Set power when the propeller holds 850 rpm.", "Propeller 1 released"},
    {"Propeller 2 held at about 1070 rpm (#2 PEC)", "Condition lever 2 left START & FEATHER in flight while power lever 2 was too far forward",
     "By hand: both power levers to FLT IDLE, condition lever 2 to FUEL OFF, then start engine 2 again.",
     "Keep the power levers at FLT IDLE and move condition lever 2 to MIN / 850. Set power when the propeller holds 850 rpm.", "Propeller 2 released"},
    {"Flaps locked (FLAP POWER)", "The flap lever was moved, or the flaps were moving, without No. 1 hydraulic pressure",
     "By hand: get normal No. 1 pressure first (engine 1 running). Pull the FLAPS CONT breaker (L7, left panel, behind the captain) and push it in.",
     "Then leave the flap lever alone for 30 s on the ground or 20 s in flight. If it moves too early, the flaps lock again.", "Flaps released: move the lever only with No. 1 pressure"},
    {"PTU locked out (PTU CNTRL FAIL)", "The power transfer unit was selected for 5 s, by hand or by itself, without pressure from engine 1 to work with",
     "By hand: get No. 1 pressure first (engine 1 running). Pull breaker HYD PWR XFER (L8, lower right panel), push it in and wait 5 s.",
     "Without No. 1 pressure push PTU CNTRL so that ON goes out. With flaps out and the parking brake released it selects itself again.", "PTU switched off, FAIL cleared"},
    {"PTU has no power (HYD PWR XFER breaker is out)", "PTU CNTRL does nothing while its breaker is out",
     "By hand: push in breaker HYD PWR XFER, position L8 on the right panel behind the first officer.",
     "On the tablet it is under Maintenance > Circuit breakers > Right.", "HYD PWR XFER breaker pushed in"},
    {"Propeller 1 held at about 1070 rpm (#1 PEC)", "Condition lever 1 left START & FEATHER in flight while power lever 1 was too far forward",
     "By hand on the ground: condition lever 1 back to START & FEATHER.", "Then move it forward again with the power levers at DISC.", "Propeller 1 released"},
    {"Propeller 2 held at about 1070 rpm (#2 PEC)", "Condition lever 2 left START & FEATHER in flight while power lever 2 was too far forward",
     "By hand on the ground: condition lever 2 back to START & FEATHER.", "Then move it forward again with the power levers at DISC.", "Propeller 2 released"}};
  for (int i = 0; i < kLockN; i++)
    if (lock_on(i) && n-- == 0) { if (id) *id = i; return &K[i < 2 && S.on_ground ? kLockN + i : i]; }
  return nullptr;
}
void lock_clear(int id) {
  if (id < 0 || id >= kLockN) return;
  if (id == 4) cb_set(CB_HYD_PWR_XFER, true); else SX.lock_clr[id] = true;
}
int fail_active() { int n = 0; for (int k = 0; k < kFailN; k++) n += g_fail[k]; return n; }
double fail_rnd_at() { return g_rnd_at; }

const char *fail_cue(int k) { parts_init(); return k >= 0 && k < kFailN && g_cue[k] >= 0 ? wtx(kCue[g_cue[k]].cue) : ""; }
bool fail_ind_only(int k) { parts_init(); return k >= 0 && k < kFailN && g_cue[k] >= 0 && kCue[g_cue[k]].ind; }
const char *fail_phase_name(int p) {
  static const char *const N[PH_N] = {"Take-off roll", "Lift-off", "Climb", "Cruise", "Descent", "Approach", "Touchdown"};
  return p >= 0 && p < PH_N ? N[p] : "";
}
double fail_v1() {   // the captain's PFD V1 bug, else the V1 the EFB sent (0 = not set)
  const double b = lget("DH8D_BUG_V1");
  if (b == b && b > 30) return b;
  const double s = lget("DH8D_PERF_V1");
  return s == s && s > 30 ? s : 0;
}
int fail_trig(int k) { return k >= 0 && k < kFailN ? g_arm[k].trig : FT_NONE; }
double fail_trig_val(int k) { return k >= 0 && k < kFailN ? g_arm[k].val : 0; }
int fail_armed() { int n = 0; for (int k = 0; k < kFailN; k++) n += g_arm[k].trig != FT_NONE; return n; }
static const char *ft(int ft_) { static char b[4][16]; static int r = 0; char *s = b[r = (r + 1) & 3];   // 12,500
  const int v = std::abs(ft_);
  if (v >= 1000) std::snprintf(s, 16, "%s%d,%03d", ft_ < 0 ? "-" : "", v / 1000, v % 1000); else std::snprintf(s, 16, "%d", ft_);
  return s;
}
static void arm_text(const Arm &a, char *s, int n) {
  s[0] = 0;
  switch (a.trig) {
    case FT_IAS: std::snprintf(s, n, "IAS passing %.0f kt (%s)", a.val, a.dir > 0 ? "rising" : "falling"); break;
    case FT_V1: {
      const double v1 = fail_v1();
      if (v1 > 0) std::snprintf(s, n, "at V1 on the take-off roll (V1 %.0f kt)", v1);
      else std::snprintf(s, n, "at V1 on the take-off roll (V1 not set yet)");
      break;
    }
    case FT_ALT: std::snprintf(s, n, "%s through %s ft", a.dir > 0 ? "climbing" : "descending", ft((int)std::lround(a.val))); break;
    case FT_TIME: {
      const double left = std::fmax(0, a.t_fire - now());
      std::snprintf(s, n, "after %.0f min (in %d:%02d)", a.val, (int)(left / 60), (int)std::fmod(left, 60));
      break;
    }
    case FT_RANDOM: std::snprintf(s, n, "at a random moment within %.0f min", a.val); break;
    case FT_PHASE: std::snprintf(s, n, "at %s", fail_phase_name((int)a.val)); break;
    default: break;
  }
}
// "IAS passing 120 kt (rising)", "climbing through 3,000 ft", "after 5 min (in 4:30)", "at Lift-off" ...
const char *fail_trig_text(int k) {
  static char b[4][96]; static int r = 0;
  char *s = b[r = (r + 1) & 3];
  s[0] = 0;
  if (k >= 0 && k < kFailN) arm_text(g_arm[k], s, 96);
  return s;
}
// the same text for a trigger not armed yet (the arm editor's preview, from the aircraft state now)
const char *fail_trig_preview(int trig, double val) {
  static char s[96];
  Arm a{};
  a.trig = trig; a.val = val;
  a.dir = trig == FT_IAS ? (S.ias <= val ? 1 : -1) : trig == FT_ALT ? (S.alt <= val ? 1 : -1) : 0;
  a.t_fire = now() + val * 60;
  arm_text(a, s, sizeof s);
  return s;
}
bool fail_arm(int k, int trig, double val) {
  if (k < 0 || k >= kFailN || trig <= FT_NONE || trig >= FT_N || g_fail[k]) return false;
  Arm a{};
  a.trig = trig; a.val = val;
  if (trig == FT_IAS) a.dir = S.ias <= val ? 1 : -1;
  if (trig == FT_ALT) a.dir = S.alt <= val ? 1 : -1;
  if (trig == FT_TIME) a.t_fire = now() + std::fmax(0, val) * 60;
  if (trig == FT_RANDOM) a.t_fire = now() + 5 + (rnd() % 10000) / 10000.0 * std::fmax(0, val * 60 - 5);
  a.seen_gnd = S.on_ground; a.seen_air = !S.on_ground;
  g_arm[k] = a;
  dh8::log("efb: failure %s armed: %s", kFail[k].name, fail_trig_text(k));
  return true;
}
void fail_disarm(int k) {
  if (k < 0 || k >= kFailN || g_arm[k].trig == FT_NONE) return;
  g_arm[k].trig = FT_NONE;
  dh8::log("efb: failure %s disarmed", kFail[k].name);
}
void fail_disarm_all() { for (int k = 0; k < kFailN; k++) fail_disarm(k); }

// one armed item: true when its trigger condition is met this frame
static bool trig_met(Arm &a, double dt) {
  a.seen_gnd |= S.on_ground; a.seen_air |= !S.on_ground;
  switch (a.trig) {
    case FT_IAS: return a.dir > 0 ? S.ias >= a.val : S.ias <= a.val;
    case FT_V1: { const double v1 = fail_v1(); return S.on_ground && v1 > 0 && S.ias >= v1; }
    case FT_ALT: return a.dir > 0 ? S.alt >= a.val : S.alt <= a.val;
    case FT_TIME: case FT_RANDOM: return now() >= a.t_fire;
    case FT_PHASE: {
      bool c = false; double need = 0;
      switch ((int)a.val) {
        case PH_TO_ROLL: c = S.on_ground && S.gs > 40; need = 0.5; break;
        case PH_LIFTOFF: c = !S.on_ground && a.seen_gnd; need = 0.5; break;                  // left the ground since arming
        case PH_CLIMB: c = !S.on_ground && S.vs > 500 && S.ra > 400; need = 5; break;
        case PH_CRUISE: c = !S.on_ground && std::fabs(S.vs) < 300 && S.ra > 3000; need = 60; break;
        case PH_DESCENT: c = !S.on_ground && S.vs < -500 && S.ra > 1500; need = 10; break;
        case PH_APPROACH: c = !S.on_ground && S.ra < 2000 && S.vs < -300; need = 5; break;
        case PH_TOUCHDOWN: c = S.on_ground && a.seen_air; need = 0.2; break;                 // on the ground after flying
        default: break;
      }
      a.tmr = c ? a.tmr + dt : 0;
      return c && a.tmr >= need;
    }
    default: return false;
  }
}

static const double kCatRate[16] = {1.2, 0.8, 1.5, 0.6, 0.2, 0.6, 0.8, 1.0, 0.9, 0.8, 1.0, 1.0, 0.8, 0.3, 0.7, 1.2};
bool fail_rnd_cat_on(int c) { return c >= 0 && c < kFailCatN && !(SET.rnd_excl & (1 << c)); }
int fail_rnd_pick() { return g_rnd_at > 0 ? g_rnd_pick : -1; }
int fail_rnd_choose() {   // weighted pick over the allowed groups, items not active and not armed; -1 none allowed
  int cnt[16] = {0};
  for (int k = 0; k < kFailN; k++) if (kFail[k].cat >= 0 && kFail[k].cat < 16 && !g_fail[k] && g_arm[k].trig == FT_NONE) cnt[kFail[k].cat]++;
  double tot = 0;
  for (int c = 0; c < kFailCatN && c < 16; c++) if (cnt[c] && fail_rnd_cat_on(c)) tot += kCatRate[c];
  if (tot <= 0) return -1;
  double r = (rnd() % 1000000) / 1000000.0 * tot;
  int cat = -1;
  for (int c = 0; c < kFailCatN && c < 16; c++) {
    if (!cnt[c] || !fail_rnd_cat_on(c)) continue;
    cat = c;
    if ((r -= kCatRate[c]) < 0) break;
  }
  int i = (int)(rnd() % (unsigned)cnt[cat]);
  for (int k = 0; k < kFailN; k++)
    if (kFail[k].cat == cat && !g_fail[k] && g_arm[k].trig == FT_NONE && i-- == 0) return k;
  return -1;
}
static double rnd_window() { return SET.rnd_fail == 3 ? 600 : SET.rnd_fail == 1 ? 1800 : 7200; }   // s (Settings > Realism)
static void rnd_arm(double first) {
  g_rnd_at = now() + first + (rnd() % 10000) / 10000.0 * rnd_window();
  g_rnd_pick = fail_rnd_choose();
}

struct Esc { int w; int eng; double t; const char *key; };
static const Esc kEsc[] = {
  {W_ENG1_OIL_PRESS, 1, 60, "ENG_FLAMEOUT1"},   // engine left running at power without oil pressure -> engine lost
  {W_ENG2_OIL_PRESS, 2, 60, "ENG_FLAMEOUT2"},
  {W_DC_GEN1_HOT, 0, 180, "DC_GEN1"},           // generator left on line hot -> generator fails
  {W_DC_GEN2_HOT, 0, 180, "DC_GEN2"},
  {W_AC_GEN1_HOT, 0, 180, "AC_GEN1"},
  {W_AC_GEN2_HOT, 0, 180, "AC_GEN2"},
  {W_L_TRU_HOT, 0, 180, "TRU_L"},
  {W_R_TRU_HOT, 0, 180, "TRU_R"},
  {W_HYD1_FLUID_HOT, 0, 300, "EDP1"},           // pump left on with hot fluid -> pump lost
  {W_HYD2_FLUID_HOT, 0, 300, "EDP2"},
};
static const int kEscN = (int)(sizeof kEsc / sizeof kEsc[0]);
static double g_esc_t[kEscN];
static int g_esc_k[kEscN];
static void escalate(double dt) {
  static bool init = false;
  if (!init) { init = true; for (int e = 0; e < kEscN; e++) { g_esc_k[e] = -1; for (int k = 0; k < kFailN; k++) if (!std::strcmp(kFail[k].key, kEsc[e].key)) { g_esc_k[e] = k; break; } } }
  for (int e = 0; e < kEscN; e++) {
    const Esc &x = kEsc[e];
    bool c = SET.fail_escal && g_esc_k[e] >= 0 && !g_fail[g_esc_k[e]] && WS.raw[x.w];
    if (c && x.eng) c = S.en.running[x.eng - 1] && S.en.trq[x.eng - 1] > 20;
    g_esc_t[e] = c ? g_esc_t[e] + dt : 0;
    if (g_esc_t[e] >= x.t) {
      g_esc_t[e] = 0;
      dh8::log("efb: %s ignored for %.0f s: follow-on failure %s", kWarn[x.w].legend, x.t, kFail[g_esc_k[e]].name);
      fail_set(g_esc_k[e], true);
    }
  }
}

void fail_update() {
  parts_init();
  static int last_mode = -1;
  static double last_t = -1;
  const double t_now = now(), dt = last_t < 0 ? 0 : std::fmax(0, std::fmin(1, t_now - last_t));
  last_t = t_now;
  if (SET.rnd_fail != last_mode) {
    last_mode = SET.rnd_fail;
    g_seed ^= (unsigned)(utc_sec() * 1000) + 0x1234567u;
    if (SET.rnd_fail == 0) g_rnd_at = -1;
    else rnd_arm(60);
  }
  // armed failures
  for (int k = 0; k < kFailN; k++) {
    Arm &a = g_arm[k];
    if (a.trig == FT_NONE) continue;
    if (g_fail[k]) { a.trig = FT_NONE; continue; }
    if (trig_met(a, dt)) {
      dh8::log("efb: armed failure %s fired (%s; IAS %.0f kt, ALT %.0f ft, %s)", kFail[k].name, fail_trig_text(k), S.ias, S.alt,
                S.on_ground ? "on ground" : "airborne");
      fail_set(k, true);
    }
  }
  // a failure the aircraft cleared itself (fire put out, smoke extinguished, prop de-ice reset by the crew): repaired here too
  for (int k = 0; k < kFailN; k++) {
    if (!g_fail[k] || kFail[k].sim || !g_nparts[k]) continue;
    bool zero = true;
    for (int a = 0; a < g_nparts[k] && zero; a++) {
      const Part &q = g_part[k][a];
      if (q.id < 0) { zero = false; break; }
      const double v = dh8::lvar_get(q.id);
      zero = !(v == v) || v < 0.5;
    }
    g_zero_t[k] = zero ? g_zero_t[k] + dt : 0;
    if (g_zero_t[k] > 1.0) {
      dh8::log("efb: failure %s cleared by the aircraft", kFail[k].name);
      fail_set(k, false);
    }
  }
  lset("DH8D_FAIL_ANY", fail_active() ? 1 : 0);
  lset("DH8D_FAIL_ARMED", fail_armed());
  escalate(dt);
  if (g_rnd_at > 0 && now() >= g_rnd_at) {
    g_rnd_at = -1;
    if (!S.on_ground || S.gs > 40) {
      // the pick made at arming (instructor view) unless its group was switched off or it failed meanwhile
      if (g_rnd_pick < 0 || g_fail[g_rnd_pick] || g_arm[g_rnd_pick].trig != FT_NONE || !fail_rnd_cat_on(kFail[g_rnd_pick].cat)) g_rnd_pick = fail_rnd_choose();
      if (g_rnd_pick >= 0) { fail_set(g_rnd_pick, true); dh8::log("efb: random failure fired"); }
      if (SET.rnd_multi && SET.rnd_fail) rnd_arm(30);  // several: each one arms the next within the window
    } else g_rnd_at = now() + 120;                      // not while parked / taxiing: try again later
  }
}

// ---- state slots (keep.h)
DH8D_KEEP(armed) {                                         // failures waiting for their moment, by name
  for (int i = 0; i < kFailN; i++) {
    Arm &a = g_arm[i];
    if (k.save && a.trig == FT_NONE) continue;
    double v[7] = {(double)a.trig, a.val, (double)a.dir, a.t_fire - now(), a.tmr, a.seen_gnd ? 1.0 : 0.0, a.seen_air ? 1.0 : 0.0};
    if (!k.num(kFail[i].key, v, 7)) { a.trig = FT_NONE; continue; }
    if (!k.save) a = {(int)v[0], v[1], (int)v[2], v[3] + now(), v[4], v[5] > 0.5, v[6] > 0.5};
  }
}
// ---- end of state slots

}  // namespace efb
}  // namespace dh8d

#ifdef DH8D_EFB_SMOKE
__attribute__((visibility("default"), export_name("dh8defb_smoke_rnd"))) void dh8defb_smoke_rnd(int n) {
  int c[16] = {0}, none = 0;
  for (int i = 0; i < n; i++) { const int k = dh8d::efb::fail_rnd_choose(); if (k < 0) none++; else c[dh8d::efb::kFail[k].cat & 15]++; }
  char b[256]; int j = 0;
  for (int i = 0; i < 16; i++) j += std::snprintf(b + j, sizeof b - j, "%s%d", i ? "," : "", c[i]);
  dh8::log("EFBRND|%s|%d", b, none);
}
#endif
