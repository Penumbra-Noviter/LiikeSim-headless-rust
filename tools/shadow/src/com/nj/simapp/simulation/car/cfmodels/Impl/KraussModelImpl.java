/*
 * Decompiled with CFR 0.152.
 * 
 * Could not load the following classes:
 *  org.jetbrains.annotations.NotNull
 */
package com.nj.simapp.simulation.car.cfmodels.Impl;

import com.nj.simapp.simulation.car.cfmodels.Impl.CarFollowingImpl;
import com.nj.simapp.simulation.car.cfmodels.KraussModel;
import com.nj.simapp.simulation.car.dto.VehicleDto;
import com.nj.simapp.simulation.car.main.Director;
import com.nj.simapp.simulation.car.util.SimPropertyConst;
import java.util.Objects;
import org.jetbrains.annotations.NotNull;

public class KraussModelImpl
extends CarFollowingImpl
implements KraussModel {
    private static volatile KraussModelImpl singleton;

    private KraussModelImpl() {
    }

    /*
     * WARNING - Removed try catching itself - possible behaviour change.
     * Enabled force condition propagation
     * Lifted jumps to return sites
     */
    public static KraussModelImpl getSingleton() {
        if (singleton != null) return singleton;
        Class<KraussModelImpl> clazz = KraussModelImpl.class;
        synchronized (KraussModelImpl.class) {
            if (singleton != null) return singleton;
            singleton = new KraussModelImpl();
                return singleton;
        }
    }

    /*
     * WARNING - void declaration
     */
    @Override
    public double stopSpeed(@NotNull VehicleDto veh, double speed, double gap, double d) {
        double decel = d;
        if (veh == null) {
            KraussModelImpl.$$$reportNull$$$0(0);
        }
        return Math.min(this.maximumSafeStopSpeed(veh, gap, (double)decel, speed, false, Director.getInstance().getTimeLength()), this.maxNextSpeed(speed, veh));
    }

    @Override
    public double followSpeed(VehicleDto veh, double speed, double gap2pred, double predSpeed, double predMaxDecel) {
        // ---- 探针（只读，仅打印）：定位原版连接器入口 1 s 驻留的判据 ----
        try {
            if (veh.isTransfer() && speed < 0.3 && gap2pred < 8.0) {
                VehicleDto p = veh.getPredVehicle();
                StringBuilder sb = new StringBuilder(300);
                sb.append("[GB] id=").append(veh.getVehicleId())
                  .append(" isTr=").append(veh.isTransfer())
                  .append(" edge=").append(veh.getEdgeId())
                  .append(" lane=").append(veh.getLaneId())
                  .append(" travelPos=").append(veh.getTravelPos())
                  .append(" travelPosRe=").append(veh.getTravelPosRe())
                  .append(" transferPos=").append(veh.getTransferPos())
                  .append(" nextConnLen=").append(veh.getNextConnection() == null ? "-1" : veh.getNextConnection().getLength())
                  .append(" speed=").append(speed)
                  .append(" gap2pred=").append(gap2pred)
                  .append(" predSpd=").append(predSpeed)
                  .append(" predMaxDec=").append(predMaxDecel);
                if (p == null) {
                    sb.append(" pred=null");
                } else {
                    sb.append(" | pred=").append(p.getVehicleId())
                      .append(" pIsTr=").append(p.isTransfer())
                      .append(" pEdge=").append(p.getEdgeId())
                      .append(" pLane=").append(p.getLaneId())
                      .append(" pTravelPos=").append(p.getTravelPos())
                      .append(" pTransferPos=").append(p.getTransferPos())
                      .append(" pSpeed=").append(p.getSpeed());
                }
                StackTraceElement[] st = new Throwable().getStackTrace();
                StringBuilder callers = new StringBuilder();
                for (int si = 1; si < Math.min(st.length, 4); si++) {
                    callers.append(" << ").append(st[si].getClassName()).append(".").append(st[si].getMethodName()).append(":").append(st[si].getLineNumber());
                }
                sb.append(callers);
                System.out.println(sb.toString());
            }
        } catch (Throwable t) {
            System.out.println("[GB] probe-error " + t);
        }
        double vsafe = this.maximumSafeFollowSpeed(veh, gap2pred, speed, predSpeed, predMaxDecel);
        double vmin = this.minNextSpeedEmergency(veh, speed);
        double vmax = this.maxNextSpeed(speed, veh);
        if (veh.getVehicleType().getClassName().contains("\u81ea\u52a8\u9a7e\u9a76")) {
            if (predSpeed <= 4.17 && predSpeed > 0.0) {
                if (gap2pred > 5.0) {
                    return Math.max(Math.min(vsafe, vmax), vmin);
                }
                return predSpeed;
            }
            if (predSpeed <= 16.67 && predSpeed > 4.17) {
                if (gap2pred > 20.0) {
                    return Math.max(Math.min(vsafe, vmax), vmin);
                }
                return predSpeed;
            }
            if (predSpeed > 16.67) {
                if (gap2pred > 50.0) {
                    return Math.max(Math.min(vsafe, vmax), vmin);
                }
                return predSpeed;
            }
            return Math.max(Math.min(vsafe, vmax), vmin);
        }
        return Math.max(Math.min(vsafe, vmax), vmin);
    }

    @Override
    public double maximumSafeStopSpeed(VehicleDto veh, double gap, double decel, double currentSpeed, boolean onInsertion, double headway) {
        double vsafe = this.maximumSafeStopSpeed(veh, gap, decel, headway);
        return vsafe;
    }

    /*
     * WARNING - void declaration
     */
    @Override
    public double maxNextSpeed(double speed, @NotNull VehicleDto vehicleDto) {
        VehicleDto veh = vehicleDto;
        if (vehicleDto == null) {
            KraussModelImpl.$$$reportNull$$$0(1);
        }
        return Math.min(speed + this.accel2speed(veh.getVehicleType().getMaxAccel().floatValue()), (double)veh.getVehicleType().getMaxSpeedCopy().floatValue());
    }

    @Override
    public double maximumSafeFollowSpeed(VehicleDto veh, double gap, double egoSpeed, double predSpeed, double predMaxDecel) {
        double origSafeDecel;
        double headway = veh.getVehicleType().getTau().floatValue();
        double safe_location = this.minSafeDistance(veh.getVehicleType().getMaxDecel(), Float.valueOf((float)predMaxDecel), egoSpeed, predSpeed, gap);
        double targetSpeedToGet = this.maximumSafeStopSpeed(veh, gap + this.brakeGap(predSpeed, Math.max((double)veh.getVehicleType().getMaxDecel().floatValue(), predMaxDecel), 0.0) - (double)veh.getVehicleType().getMinGap().floatValue(), veh.getVehicleType().getMaxDecel().floatValue(), egoSpeed, false, headway);
        if ((double)veh.getVehicleType().getMaxDecel().floatValue() != (double)veh.getVehicleType().getEmergencyDecel().floatValue() && (origSafeDecel = this.speed2accel(egoSpeed - targetSpeedToGet)) > (double)veh.getVehicleType().getMaxDecel().floatValue() + 1.0E-9) {
            double safeDecel = 1.2 * this.calculateEmergencyDeceleration(veh, gap, egoSpeed, predSpeed, predMaxDecel);
            safeDecel = Math.max(safeDecel, (double)veh.getVehicleType().getMaxDecel().floatValue());
            safeDecel = Math.min(safeDecel, origSafeDecel);
            targetSpeedToGet = egoSpeed - this.accel2speed(safeDecel);
        }
        assert (targetSpeedToGet >= 0.0);
        return targetSpeedToGet;
    }

    public double minSafeDistance(Float egoMaxDecel, Float preMaxDecel, double egoSpeed, double predSpeed, Double gap2pred) {
        double minSafeDistance;
        if (Objects.equals(egoMaxDecel, preMaxDecel)) {
            double egoDistance;
            float preStopTime = (float)(predSpeed / (double)preMaxDecel.floatValue());
            if (preStopTime < SimPropertyConst.REACTION_TIME.floatValue()) {
                float egoStopTime = (float)(egoSpeed / (double)egoMaxDecel.floatValue());
                egoDistance = egoSpeed * (double)egoStopTime - (double)(egoMaxDecel.floatValue() * egoStopTime * egoStopTime / 2.0f) + (double)SimPropertyConst.REACTION_TIME.floatValue() * egoSpeed;
            } else {
                egoDistance = egoSpeed * (double)preStopTime - (double)(egoMaxDecel.floatValue() * (preStopTime - SimPropertyConst.REACTION_TIME.floatValue()) * (preStopTime - SimPropertyConst.REACTION_TIME.floatValue()) / 2.0f) + egoSpeed * (double)SimPropertyConst.REACTION_TIME.floatValue();
            }
            double preDistance = predSpeed * (double)preStopTime - (double)(preMaxDecel.floatValue() * preStopTime * preStopTime / 2.0f) + gap2pred;
            minSafeDistance = preDistance > egoDistance ? gap2pred / 2.0 : gap2pred * 2.0;
        } else {
            float egoStopTime;
            double egoDistance;
            float catchSpeedEqualTime = (float)((egoSpeed - predSpeed) / (double)(egoMaxDecel.floatValue() - preMaxDecel.floatValue()));
            double preDistance = gap2pred + predSpeed * (double)catchSpeedEqualTime - (double)(preMaxDecel.floatValue() * catchSpeedEqualTime * catchSpeedEqualTime / 2.0f);
            minSafeDistance = catchSpeedEqualTime >= SimPropertyConst.REACTION_TIME.floatValue() ? ((egoDistance = egoSpeed * (double)catchSpeedEqualTime - (double)(egoMaxDecel.floatValue() * (catchSpeedEqualTime - SimPropertyConst.REACTION_TIME.floatValue()) * (catchSpeedEqualTime - SimPropertyConst.REACTION_TIME.floatValue()) / 2.0f) + egoSpeed * (double)SimPropertyConst.REACTION_TIME.floatValue()) > preDistance ? preDistance + gap2pred - egoDistance + gap2pred : gap2pred / 2.0) : (preDistance > (egoDistance = egoSpeed * (double)(egoStopTime = (float)(egoSpeed / (double)egoMaxDecel.floatValue())) - (double)(egoMaxDecel.floatValue() * egoStopTime * egoStopTime / 2.0f) + (double)SimPropertyConst.REACTION_TIME.floatValue() * egoSpeed) ? gap2pred / 2.0 : gap2pred * 2.0);
        }
        return minSafeDistance;
    }

    @Override
    public double calculateEmergencyDeceleration(VehicleDto vehicleDto, double gap, double egoSpeed, double predSpeed, double predMaxDecel) {
        if (gap <= 0.0) {
            return vehicleDto.getVehicleType().getEmergencyDecel().floatValue();
        }
        double predBrakeDist = 0.5 * predSpeed * predSpeed / predMaxDecel;
        double targetDeceleration1 = 0.5 * egoSpeed * egoSpeed / (gap + predBrakeDist);
        if (targetDeceleration1 <= predMaxDecel) {
            return targetDeceleration1;
        }
        double targetDeceleration2 = 0.5 * (egoSpeed * egoSpeed - predSpeed * predSpeed) / gap;
        return targetDeceleration2;
    }

    @Override
    public double minNextSpeedEmergency(VehicleDto veh, double speed) {
        return Math.max(speed - this.accel2speed(veh.getVehicleType().getEmergencyDecel().floatValue()), 0.0);
    }

    @Override
    public double brakeGap(double speed, double myDecel, double myHeadwayTime) {
        if (speed <= 0.0) {
            return 0.0;
        }
        return speed * (myHeadwayTime + 0.5 * speed / myDecel);
    }

    @Override
    public double freeSpeed(VehicleDto veh, double speed, double seen, double maxSpeed, boolean onInsertion) {
        if (maxSpeed < 0.0) {
            return maxSpeed;
        }
        if (veh.getVehicleType().getClassName().contains("\u81ea\u52a8\u9a7e\u9a76")) {
            return maxSpeed;
        }
        double vSafe = this.freeSpeed(speed, veh.getVehicleType().getMaxAccel().floatValue(), seen, maxSpeed, onInsertion, Director.getInstance().getTimeLength());
        if (vSafe > maxSpeed && speed > maxSpeed) {
            return speed - this.accel2speed(4.0);
        }
        return Math.min(vSafe, maxSpeed);
    }

    @Override
    public double freeSpeed(double currentSpeed, double accel, double dist, double targetSpeed, boolean onInsertion, double actionStepLength) {
        assert (currentSpeed >= 0.0);
        assert (targetSpeed >= 0.0);
        double time_cost = onInsertion ? 0.0 : actionStepLength;
        double beginning_speed = currentSpeed;
        double ending_speed = targetSpeed;
        if (this.speed2accel(targetSpeed - currentSpeed) > accel + 1.0E-9) {
            return currentSpeed + this.accel2speed(accel);
        }
        double b = accel;
        double exactDistance = dist - 1.0E-9;
        if (0.5 * (beginning_speed + ending_speed) * time_cost >= exactDistance) {
            return beginning_speed + (double)Director.getInstance().getTimeLength() * (ending_speed - beginning_speed) / actionStepLength;
        }
        double q = (time_cost * beginning_speed - 2.0 * exactDistance) * b - ending_speed * ending_speed;
        double p = 0.5 * b * time_cost;
        double vN = -p + Math.sqrt(p * p - q);
        return beginning_speed + (double)Director.getInstance().getTimeLength() * (vN - beginning_speed) / actionStepLength;
    }

    private static /* synthetic */ void $$$reportNull$$$0(int n) {
        Object[] objectArray;
        Object[] objectArray2 = new Object[3];
        objectArray2[0] = "veh";
        objectArray2[1] = "com/nj/simapp/simulation/car/cfmodels/Impl/KraussModelImpl";
        switch (n) {
            default: {
                objectArray = objectArray2;
                objectArray2[2] = "stopSpeed";
                break;
            }
            case 1: {
                objectArray = objectArray2;
                objectArray2[2] = "maxNextSpeed";
                break;
            }
        }
        throw new IllegalArgumentException(String.format("Argument for @NotNull parameter '%s' of %s.%s must not be null", objectArray));
    }
}

