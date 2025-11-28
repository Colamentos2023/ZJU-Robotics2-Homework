function [] = ekf_localization()
 
% Homework for ekf localization
% Modified by YH on 09/09/2019, thanks to the original open source
% Any questions please contact: zjuyinhuan@gmail.com

    close all;
    clear all;

    disp('EKF Start!')

    time = 0;
    global endTime; % [sec]
    endTime = 60;
    global dt;
    dt = 0.1; % [sec]

    removeStep = 5;

    nSteps = ceil((endTime - time)/dt);

    estimation.time=[];
    estimation.u=[];
    estimation.GPS=[];
    estimation.xOdom=[];
    estimation.xEkf=[];
    estimation.xTruth=[];

    % State Vector [x y yaw]'
    xEkf=[0 0 0]';
    PxEkf = eye(3);

    % Ground True State
    xTruth=xEkf;

    % Odometry Only
    xOdom=xTruth;

    % Observation vector [x y yaw]'
    z=[0 0 0]';

    % Simulation parameter
    global noiseQ
    noiseQ = diag([0.1 0 degreeToRadian(10)]).^2; %[Vx Vy yawrate]

    global noiseR
    noiseR = diag([0.5 0.5 degreeToRadian(5)]).^2;%[x y yaw]
    
    % Covariance Matrix for motion
    theta0 = xEkf(3);
    Vt0 = [dt*cos(theta0), -dt*sin(theta0), 0;   % ∂g/∂u, SE(2) 控制雅各比
           dt*sin(theta0),  dt*cos(theta0), 0;
           0,               0,              dt];
    convQ = Vt0 * noiseQ * Vt0';

    % Covariance Matrix for observation
    convR = noiseR;

    % Other Intial
    u = robotControl(time);

    % Main loop
    for i=1 : nSteps
        time = time + dt;
        % Input
        u=robotControl(time);
        % Observation
        [z,xTruth,xOdom,u]=prepare(xTruth, xOdom, u);

        % ------ Kalman Filter --------
        % Predict
        G = jacobF(xEkf, u);
        theta = xEkf(3);
        Vt = [dt*cos(theta), -dt*sin(theta), 0;
              dt*sin(theta),  dt*cos(theta), 0;
              0,              0,             dt];
        H = jacobH(xEkf);
        convQ = Vt * noiseQ * Vt';
        xEkf = doMotion(xEkf, u);
        PxEkf = G * PxEkf * G' + convQ;

        % Update
        K = PxEkf * H' / (H*PxEkf*H' + convR);
        innovation = doObservation(z, xEkf);
        xEkf = xEkf + K * innovation;
        PxEkf = (eye(3) - K*H) * PxEkf;
        % -----------------------------

        % Simulation estimation
        estimation.time=[estimation.time; time];
        estimation.xTruth=[estimation.xTruth; xTruth'];
        estimation.xOdom=[estimation.xOdom; xOdom'];
        estimation.xEkf=[estimation.xEkf;xEkf'];
        estimation.GPS=[estimation.GPS; z'];
        estimation.u=[estimation.u; u'];

        % Plot in real time
        % Animation (remove some flames)
        if rem(i,removeStep)==0
            %hold off;
            plot(estimation.GPS(:,1),estimation.GPS(:,2),'*m', 'MarkerSize', 5);hold on;
            plot(estimation.xOdom(:,1),estimation.xOdom(:,2),'.k', 'MarkerSize', 10);hold on;
            plot(estimation.xEkf(:,1),estimation.xEkf(:,2),'.r','MarkerSize', 10);hold on;
            plot(estimation.xTruth(:,1),estimation.xTruth(:,2),'.b', 'MarkerSize', 10);hold on;
            axis equal;
            grid on;
            drawnow;
            %movcount=movcount+1;
            %mov(movcount) = getframe(gcf);
        end 
    end
    close
    
    finalPlot(estimation);
 
end

% control
function u = robotControl(time)
    global endTime;

    T = 10; % sec
    Vx = 1.0; % m/s
    Vy = 0.2; % m/s
    yawrate = 5; % deg/s
    
    % half
    if time > (endTime/2)
        yawrate = -5;
    end
    
    u =[ Vx*(1-exp(-time/T)) Vy*(1-exp(-time/T)) degreeToRadian(yawrate)*(1-exp(-time/T))]';
    
end

% all observations for 
function [z, xTruth, xOdom, u] = prepare(xTruth, xOdom, u)
    global noiseQ;
    global noiseR;

    % Ground Truth
    xTruth=doMotion(xTruth, u);
    % add Motion Noises
    u=u+noiseQ*randn(3,1);
    % Odometry Only
    xOdom=doMotion(xOdom, u);
    % add Observation Noises
    z=xTruth+noiseR*randn(3,1);
end


% Motion Model
function x = doMotion(x, u)
    global dt;
    theta = x(3);
    Vx = u(1); Vy = u(2); w = u(3);
    x = [ x(1) + dt*( Vx*cos(theta) - Vy*sin(theta) );
          x(2) + dt*( Vx*sin(theta) + Vy*cos(theta) );
          x(3) + dt*w ];
end

% Jacobian of Motion Model
function jF = jacobF(x, u)
    global dt;
    theta = x(3);
    Vx = u(1); Vy = u(2);
    jF = [ 1, 0, dt*(-Vx*sin(theta) - Vy*cos(theta));
           0, 1, dt*( Vx*cos(theta) - Vy*sin(theta));
           0, 0, 1 ];
end

%Observation Model
function x = doObservation(z, xPred)
    x = z - xPred;
 end

%Jacobian of Observation Model
function jH = jacobH(x)
    jH = eye(3);
end

% finally plot the results
function []=finalPlot(estimation)
    figure;
    
    plot(estimation.GPS(:,1),estimation.GPS(:,2),'*m', 'MarkerSize', 5);hold on;
    plot(estimation.xOdom(:,1), estimation.xOdom(:,2),'.k','MarkerSize', 10); hold on;
    plot(estimation.xEkf(:,1), estimation.xEkf(:,2),'.r','MarkerSize', 10); hold on;
    plot(estimation.xTruth(:,1), estimation.xTruth(:,2),'.b','MarkerSize', 10); hold on;
    legend('GPS Observations','Odometry Only','EKF Localization', 'Ground Truth');

    xlabel('X (meter)', 'fontsize', 12);
    ylabel('Y (meter)', 'fontsize', 12);
    grid on;
    axis equal;
    
    % calculate error
    errOdom = estimation.xOdom - estimation.xTruth;
    errEkf  = estimation.xEkf  - estimation.xTruth;

    % RMSE
    rmseOdom_pos = sqrt(mean(errOdom(:,1).^2 + errOdom(:,2).^2));
    rmseEkf_pos  = sqrt(mean(errEkf(:,1).^2  + errEkf(:,2).^2));

    rmseOdom_yaw = sqrt(mean(errOdom(:,3).^2));
    rmseEkf_yaw  = sqrt(mean(errEkf(:,3).^2));

    disp('===== Error (RMSE) =====');
    disp(['Odometry  RMSE Pos (m):  ', num2str(rmseOdom_pos, '%.4f')]);
    disp(['EKF       RMSE Pos (m):  ', num2str(rmseEkf_pos,  '%.4f')]);
    disp(['Odometry  RMSE Yaw (rad):', num2str(rmseOdom_yaw, '%.6f')]);
    disp(['EKF       RMSE Yaw (rad):', num2str(rmseEkf_yaw,  '%.6f')]);

end

function radian = degreeToRadian(degree)
    radian = degree/180*pi;
end