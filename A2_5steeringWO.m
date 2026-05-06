clear; close all;

% HEBI Initialization
A2_2aHEBIInit

% Camera Initialization
A2_2bCameraInit
% Capture one frame to get its size.
videoFrame = snapshot(cam);
frameSize = size(videoFrame);
% Create the video player object.
videoPlayer = vision.VideoPlayer('Position', [100 100 [frameSize(2), frameSize(1)]+30]);

% Vehicle parameters:
[R,p,g,a,n_wh] = Mecanum4W;

% start configuration
q = [0; 0; 0];
q_dot = [0; 0; 0];

% TODO 2: set maximum velocities %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Maximum velocities
v_abs = 0.5;
omega_abs = 0.5;
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

% prealloction of variables
omega_wh = zeros(n_wh,1); % velocities of wheels
runLoop = true; % flag for checking if user stops program by closing camera window
exitFlag = 0; % flag for checking if user stops program in app (B1)
t_old = wheels.getNextFeedback.time;
h_q = figure;
q_log = [];

% TODO 1: transformation matrix %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Trafomatrix from wh to B
W_T_B = get_W_T_B(R, p, g, a, n_wh);

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

% loop
while ~exitFlag && runLoop

    % Get HEBI feedback
    fbk = wheels.getNextFeedback();
    % Calculate timestep
    t = fbk.time;
    dt = t-t_old;
    t_old = t;
    
    % Get the next frame.
    videoFrame = snapshot(cam);
    % Display the annotated video frame using the video player object.
    step(videoPlayer, videoFrame);
    % Check whether the video player window has been closed.
    runLoop = isOpen(videoPlayer);

    % Read app inputs: 
    % A8 defines velocity in x, A7 velocity y direction,
    % A1 angular velocity in z, B1 stops program
    fbkIO = mobile.getNextFeedbackIO();
    v_WOx = sum(v_abs*fbkIO.a8,'omitnan');
    v_WOy = sum(v_abs*fbkIO.a7,'omitnan');
    omega_WO = sum(-omega_abs*fbkIO.a1,'omitnan');
    exitFlag = sum(fbkIO.b1,'omitnan');
    
    % velocities of vehicle in coordinate system WO
    q_dot = [v_WOx; v_WOy; omega_WO];
    
    % TODO 3: calculate velocities %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    
    
    
    
    
    
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    
    % HEBI updaten
    cmd.velocity = omega_wh';
%     disp(cmd.velocity);
    wheels.send(cmd);
        
    % plot configuration
%     figure(h_q); clf; axis equal; hold on;
%     plot(q_log(2,1),q_log(1,1),'bo');
%     plot(q_log(2,:),q_log(1,:));
%     plot(q_log(2,end),q_log(1,end),'kx');
%     veh = [cos(q_log(3,end)) -sin(q_log(3,end)); ...
%         sin(q_log(3,end)) cos(q_log(3,end))]*[-2 -2 2 2; -1 1 1 -1]...
%         +[q_log(2,end); q_log(1,end)];
%     plot(veh(1,:),veh(2,:));
%     drawnow; hold off;

    % Für dt Sekunden warten
    pause(0.01);
    
end
   