clear; close all;

% HEBI Initialization
A2_2aHEBIInit;

% Camera Initialization and Visualization
% Create the face detector object.
faceDetector = vision.CascadeObjectDetector();
% Create the point tracker object.
pointTracker = vision.PointTracker('MaxBidirectionalError', 2);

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
W_T_B = get_W_T_B(R, p, g, a, n_wh);

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

% preallocation
omega_wh = zeros(n_wh,1);
runLoop = true;
numPts = 0;
% loop
while  runLoop
    
    % Set velocities to zero
    v_x = 0;
    v_y = 0;
    omega_B = 0;
    
    % FACE RECOGNITION
    % Get the next frame.
    videoFrame = snapshot(cam);
    videoFrameGray = rgb2gray(videoFrame);
    frameCount = frameCount + 1;

    if numPts < 10
        % Detection mode
        bbox = faceDetector.step(videoFrameGray);

        if ~isempty(bbox)
            % Find corner points inside the detected region.
            points = detectMinEigenFeatures(videoFrameGray, 'ROI', bbox(1, :));

            % Re-initialize the point tracker.
            xyPoints = points.Location;
            numPts = size(xyPoints,1);
            release(pointTracker);
            initialize(pointTracker, xyPoints, videoFrameGray);

            % Save a copy of the points.
            oldPoints = xyPoints;

            % Convert the rectangle represented as [x, y, w, h] into an
            % M-by-2 matrix of [x,y] coordinates of the four corners. This
            % is needed to be able to transform the bounding box to display
            % the orientation of the face.
            bboxPoints = bbox2points(bbox(1, :));

            % Convert the box corners into the [x1 y1 x2 y2 x3 y3 x4 y4]
            % format required by insertShape.
            bboxPolygon = reshape(bboxPoints', 1, []);

            % Display a bounding box around the detected face.
            videoFrame = insertShape(videoFrame, 'Polygon', bboxPolygon, 'LineWidth', 3);

            % Display detected corners.
            videoFrame = insertMarker(videoFrame, xyPoints, '+', 'Color', 'white');
        end

    else
        % Tracking mode.
        [xyPoints, isFound] = step(pointTracker, videoFrameGray);
        visiblePoints = xyPoints(isFound, :);
        oldInliers = oldPoints(isFound, :);

        numPts = size(visiblePoints, 1);

        if numPts >= 10
            % Estimate the geometric transformation between the old points
            % and the new points.
            [xform, oldInliers, visiblePoints] = estimateGeometricTransform(...
                oldInliers, visiblePoints, 'similarity', 'MaxDistance', 4);

            % Apply the transformation to the bounding box.
            bboxPoints = transformPointsForward(xform, bboxPoints);

            % Convert the box corners into the [x1 y1 x2 y2 x3 y3 x4 y4]
            % format required by insertShape.
            bboxPolygon = reshape(bboxPoints', 1, []);

            % Display a bounding box around the face being tracked.
            videoFrame = insertShape(videoFrame, 'Polygon', bboxPolygon, 'LineWidth', 3);

            % Display tracked points.
            videoFrame = insertMarker(videoFrame, visiblePoints, '+', 'Color', 'white');
            
            % TODO 4: set velocities for face following %%%%%%%%%%%%%%%%%%%
            
            %v_x
            %v_y
            %omega_B

            % Set Gains for proportional control
            K_side = 0.1;
            K_forward = 0.1;
            K_rotation = 0.1;
    
            % Set size of desired width of face. 
            % First measure and choose a value that makes sense
            desired_width = 120;

            % Measure face width
            face_width = norm(bboxPoints(2,:) - bboxPoints(1,:));

            % Calculate lateral/side center as target reference
            side_center = frameSize(2) / 2;
    
            % Calculate face center as target reference
            faceCenter = mean(bboxPoints, 1);
            faceCenter_horizontal = faceCenter(1);
            
            unlock = 1;

            if unlock == 1
                %% Define v_y (do not move to the side)
                v_y = 0;
    
                %% Define v_x (move forward)
                % Calculate the width error
                error_width = face_width - desired_width;
                % Set forward velocity proportionally to width error
                v_x = - K_forward * error_width;
    
                %% Define w (rotation)
                % Calculate the side error in position
                side_error = faceCenter_horizontal - side_center;
                % Set angular velocity proportionally to side error
                omega_B = - K_rotation * side_error;
    
                %% Set velocity limits
                % Limit velocities to maximum values
                v_x = max(min(v_x, v_abs), -v_abs);
                v_y = max(min(v_y, v_abs), -v_abs);
                omega_B = max(min(omega_B, omega_abs), -omega_abs);

            end

            %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
            
            % Reset the points.
            oldPoints = visiblePoints;
            setPoints(pointTracker, oldPoints);
            
        end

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
    
