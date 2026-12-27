function vehicle_land_detected = airLandDetected()
%AIRLANDDETECTED Output of block land_detector for a start in the air: VehicleLandDetected with every flag false.
    vehicle_land_detected = struct("timestamp", uint64(0), "ground_contact", false, "maybe_landed", false, "landed", false, ...
        "has_low_throttle", false, "vertical_movement", false, "horizontal_movement", false, "rotational_movement", false);
end
