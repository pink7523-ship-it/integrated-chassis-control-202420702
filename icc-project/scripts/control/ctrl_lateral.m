function [deltaAdd, ctrlState] = ctrl_lateral(yawRateRef, yawRate, slipAngle, vx, ctrlState, CTRL, LIM, dt)
    % 내부 상태 초기화
    if isempty(ctrlState) || ~isfield(ctrlState, 'intError')
        ctrlState.intError = 0;
        ctrlState.prevError = 0;
    end

    %% (1) AFS 보조 조향 (오버슈트 및 응답성 최적화)
    error_yawRate = yawRateRef - yawRate;
    ctrlState.intError = max(min(ctrlState.intError + (error_yawRate * dt), CTRL.LAT.intMax), -CTRL.LAT.intMax);
    error_yawRate_dot = (error_yawRate - ctrlState.prevError) / dt;
    ctrlState.prevError = error_yawRate;

    % 튜닝: Overshoot 억제, Settling time 최적화

    Kp_tune = CTRL.LAT.Kp*1.65;  
    Ki_tune = CTRL.LAT.Ki*0;
    Kd_tune = CTRL.LAT.Kd*1.45;  

    ori_steerAngle = Kp_tune * error_yawRate + Ki_tune * ctrlState.intError + Kd_tune * error_yawRate_dot;
    

    %% (2) ESC yaw Moment
    beta_th = deg2rad(3);
    K_beta = 5000;

    if abs(slipAngle) > beta_th
        ori_yawMoment = -K_beta * sign(slipAngle) * (abs(slipAngle) - beta_th);
    else
        ori_yawMoment = 0.0;
    end

    %% (3) 스케줄링 및 saturation
    vx_safe = max(vx, 1.0);
    v_ref = 22.2; % 80km/h 기준 속도
    
    afs_scale = min(v_ref / vx_safe, 1.5);
    f_vx = max(min(vx_safe / v_ref, 2.5), 0.5);

    scheduled_steerAngle = ori_steerAngle * afs_scale;
    scheduled_yawMoment  = ori_yawMoment * f_vx;

    % 속도에 따른 부스트 효과
    if vx > 15.0
        final_booster = min(vx / 11.0, 2.6); 
        scheduled_steerAngle = scheduled_steerAngle * final_booster;
    end

    deltaAdd.steerAngle = max(min(scheduled_steerAngle, LIM.MAX_STEER_ANGLE), -LIM.MAX_STEER_ANGLE);
    deltaAdd.yawMoment  = scheduled_yawMoment;
end
