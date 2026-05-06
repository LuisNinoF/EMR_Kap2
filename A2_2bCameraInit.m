%% Camera Initialization
% TODO: %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Create the ipcam object.
CameraIP = 'http://192.168.0.x/mjpg/video.mjpg';
cam = ipcam(CameraIP,'admin','1234');
% %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%