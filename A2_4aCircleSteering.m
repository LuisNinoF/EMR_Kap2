clear; close all;

% HEBI Initialization
A2_2aHEBIInit;

% Camera Initialization
A2_2bCameraInit
% Capture one frame to get its size.
videoFrame = snapshot(cam);
frameSize = size(videoFrame);
% Create the video player object.
videoPlayer = vision.VideoPlayer('Position', [100 100 [frameSize(2), frameSize(1)]+30]);

% Get vehicle parameters
[R,p,g,a,n_wh] = Mecanum4W;

% TODO 2: set maximum velocities %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Maximum velocities
v_abs = 0.5;
omega_abs = 0.5;
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

% TODO 1: transformation matrix %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Calculate motor speed for every wheel with transformation matrix
W_T_B = get_W_T_B(R, p, g, a, n_wh);

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

% preallocation
omega_wh = zeros(n_wh,1);
runLoop = true;
frameCount = 0;
% loop
while runLoop && frameCount < 100000
    
    % Set velocities to zero
    v_x = 0;
    v_y = 0;
    omega_B = 0;
    
    % Get the next frame.
    videoFrame = snapshot(cam);
    frameCount = frameCount + 1;
    
    % Search for circles in current frame
    % ctr: center of object
    % rad: radius of object
    [ctr,rad] = find_circular_object(videoFrame);
    
    if size(ctr,1)==1
        
        % Display circle being tracked.
        videoFrame = insertShape(videoFrame, 'Circle', [ctr(1,1),ctr(1,2),rad], ...
            'LineWidth', 2);
        
        % Display tracked points.
        videoFrame = insertMarker(videoFrame, ctr, '+', 'Color', 'white');

        % TODO 3: set velocities for face following %%%%%%%%%%%%%%%%%%%%%%%
        
        % Coord Sys: x is to the front, y is to the left
        % Approach 1: move in x and y, and no rotation
        % Approach 2: move in x and rotate, and not in y (Not yet)
        
        %Approach = 1;
        Approach = 2; % Let's try approach 2, maybe it works better

        % Set Gains for proportional control
        K_side = 0.1;
        K_forward = 0.1;
        K_rotation = 0.1;

        % Set size of desired radius. 
        % First measure and choose a value that makes sense
        desired_radius = 80;

        % Calculate lateral/side center as target reference
        side_center = frameSize(2) / 2;

        if Approach == 1
            %% Define v_y (move to the side)
            % Calculate the side error in position
            side_error = ctr(1,1) - side_center;
            % Set side velocity proportionally based on the side error
            v_y = - K_side * side_error;

            %% Define v_x (move forward)
            % Calculate the radius error
            error_radius = rad - desired_radius;
            % Set forward velocity proportionally to radius error
            v_x = - K_forward * error_radius;
            
            %% Define w (no rotation)
            omega_B = 0;

        elseif Approach == 2
            %% Define v_y (do not move to the side)
            v_y = 0;

            %% Define v_x (move forward)
            % Calculate the radius error
            error_radius = rad - desired_radius;
            % Set forward velocity proportionally to radius error
            v_x = - K_forward * error_radius;

            %% Define w (rotation)
            % Calculate the side error in position
            side_error = ctr(1,1) - side_center;
            % Set angular velocity proportionally to side error
            omega_B = - K_rotation * side_error;

        end

        %% Set velocity limits
        % Limit velocities to maximum values
        v_x = max(min(v_x, v_abs), -v_abs);
        v_y = max(min(v_y, v_abs), -v_abs);
        omega_B = max(min(omega_B, omega_abs), -omega_abs);

        %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    end

    % Display the annotated video frame using the video player object.
    step(videoPlayer, videoFrame);

    % Check whether the video player window has been closed.
    runLoop = isOpen(videoPlayer);
    
    % STEERING
    % Velocities in coordinate system B of vehicle 
    q_dot = [v_x; v_y; omega_B];
    
    % TODO 3: calculate velocities %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    omega_wh = W_T_B * q_dot;
    
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    
    % HEBI update
    cmd.velocity = omega_wh';
    disp(cmd.velocity);
    wheels.send(cmd);
    
    % wait for 0.01s
    pause(0.01);
    
end
    
