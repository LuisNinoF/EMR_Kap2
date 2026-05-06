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
% R: Radius
% p: Position of wheels in B
% g: gamma, angle between B axis (car) and W axis (wheels)
% a: alpha, angle between W axis (wheels) and Rollers
% n_wh: number of wheels
[R,p,g,a,n_wh] = Mecanum4W;

% TODO 2: set maximum velocities %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Maximum velocities
v_abs = 0.5; % cm/s
omega_abs = 0.5; %rad/s
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

% TODO 1: transformation matrix %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Trafomatrix from wh to B
W_T_B = get_W_T_B(R, p, g, a, n_wh);
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

% preallocation of variables
omega_wh = zeros(n_wh,1); % velocities of wheels
runLoop = true; % flag for checking if user stops program by closing camera window
exitFlag = 0; % flag for checking if user stops program in app (B1)
% loop
while  runLoop && ~exitFlag
    
    % Get the ext frame.
    videoFrame = snapshot(cam);
    % Display the annotated video frame using the video player
    % object
    step(videoPlayer, videoFrame);
    % Check whether the video player window has been closed.
    runLoop = isOpen(videoPlayer);

    % Read app inputs: 
    % A8 defines velocity in x, A7 velocity y direction,
    % A1 angular velocity in z, B1 stops program
    fbkIO = mobile.getNextFeedbackIO();
    v_Bx = sum(v_abs*fbkIO.a8,'omitnan');
    v_By = sum(v_abs*fbkIO.a7,'omitnan');
    omega_B = sum(-omega_abs*fbkIO.a1,'omitnan');
    exitFlag = sum(fbkIO.b1,'omitnan');
    % Show feedback
    fprintf('v_Bx\t\t%f\nv_By\t\t%f\nomega_B\t\t%f\nexitFlag\t%f\n\n',v_Bx,v_By,omega_B,exitFlag);
    
    % velocities of vehicle in coordinate system B
    q_dot = [v_Bx; v_By; omega_B];
    
    % TODO 3: calculate velocities %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Calculate motor speed for every wheel with transformation matrix
    omega_wh = W_T_B * q_dot;
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

    % HEBI updaten
    cmd.velocity = omega_wh';
    disp(cmd.velocity);
    wheels.send(cmd);
    
    % wait 0.01s
    pause(0.01);
    
end

% exit signal
cmdIO = CommandStruct();
cmdIO.velocity = 0;
mobile.send(cmdIO);