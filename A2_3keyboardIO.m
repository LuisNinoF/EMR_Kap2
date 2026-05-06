clear; close all;

% HEBI Initialization
A2_2aHEBIInit

% Vehicle parameters:
[R,p,g,a,n_wh] = Mecanum4W;

% Maximum velocities
v_abs     = 0.5;
omega_abs = 0.5;

% Transformation matrix
W_T_B = get_W_T_B(R,p,g,a,n_wh);

omega_wh = zeros(n_wh,1);
runLoop = true;

% Key state + last event time (shared)
keys.w = false; keys.a = false; keys.s = false; keys.d = false;
keys.q = false; keys.e = false;
lastKeyEventTic = tic;

% Create control window (use WindowKey* which are widely supported)
hFig = figure('Name','Keyboard Robot Control',...
              'WindowKeyPressFcn',@keyDown,...
              'WindowKeyReleaseFcn',@keyUp,...
              'CloseRequestFcn',@closeFig);

disp('Use WASD for x/y, Q/E for rotation, ESC to quit');

% Failsafe: if no key events for this long, stop
keyTimeout_s = 0.30;

while runLoop && ishandle(hFig)

    % If we haven't seen any key event recently, release all keys (safety)
    if toc(lastKeyEventTic) > keyTimeout_s
        keys = releaseAll(keys);
    end

    % Recompute commands from key states
    vx = v_abs     * (keys.w - keys.s);
    vy = v_abs     * (keys.a - keys.d);
    w  = omega_abs * (keys.q - keys.e);

    q_dot = [vx; vy; w];
    omega_wh = W_T_B * q_dot;

    cmd.velocity = omega_wh';
    wheels.send(cmd);

    pause(0.01);
    drawnow limitrate;  % ensure keyboard events are processed
end

% Stop robot on exit
cmd.velocity = zeros(1,n_wh);
wheels.send(cmd);

%% --- Callbacks ---

function keyDown(~,event)
    keys = evalin('base','keys');
    assignin('base','lastKeyEventTic',tic);  % refresh watchdog

    switch event.Key
        case {'w','a','s','d','q','e'}
            keys.(event.Key) = true;
            assignin('base','keys',keys);
        case 'escape'
            assignin('base','runLoop',false);
    end
end

function keyUp(~,event)
    keys = evalin('base','keys');
    assignin('base','lastKeyEventTic',tic);  % refresh watchdog

    if ismember(event.Key, {'w','a','s','d','q','e'})
        keys.(event.Key) = false;
        assignin('base','keys',keys);
    end
end

function keys = releaseAll(keys)
    keys.w = false; keys.a = false; keys.s = false; keys.d = false;
    keys.q = false; keys.e = false;
end

function closeFig(src,~)
    assignin('base','runLoop',false);
    delete(src);
end
