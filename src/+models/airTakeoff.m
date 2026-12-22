function [takeoff_status, speed_up] = airTakeoff(timestamp, p_pos)
%AIRTAKEOFF Output of block takeoff for a start in the air: state 5 (flight), full upward speed.
    takeoff_status = struct("timestamp", timestamp, "takeoff_state", uint8(5));
    speed_up = p_pos.MPC_Z_VEL_MAX_UP;
end
