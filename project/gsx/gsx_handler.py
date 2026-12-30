# Ground services script of the DH8D-fs, loaded by the add-on from the aircraft folder without any setting.
# Tug: always the one with a towbar (the nose gear is never lifted). Passengers: always over the airstair door, no jetway.
friendlyName = "DH8D-fs"
noseGearDiameter = 0.56
chocksTest = "(L:DH8D_GND_CHOCKS, number) 0.5 >"
cockpitDoorOpenTest = "(L:DH8D_FD_DOOR_POS, number) 0.5 >"
singleClass = True

def onBeforeVehicleSelect(self):
    gate = getGate()
    if gate:
        try:
            gate.pushbackType = 1
        except Exception as e:
            print("DH8D: tug type not set: %s" % e)
        try:
            if gate.hasJetway:
                gate.hasJetway = False
        except Exception as e:
            print("DH8D: jetway left as it is: %s" % e)
    if hasattr(self, '_super_onBeforeVehicleSelect'):
        return self._super_onBeforeVehicleSelect()

def onDepartureRequested(self):
    gate = getGate()
    if gate:
        try:
            gate.pushbackType = 1
        except Exception as e:
            print("DH8D: tug type not set: %s" % e)
    if hasattr(self, '_super_onDepartureRequested'):
        return self._super_onDepartureRequested()
