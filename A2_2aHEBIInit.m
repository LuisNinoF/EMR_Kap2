%% HEBI Initialization
% TODO: %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
wheels_family = 'Wheels';
% Follow same order wheel as in Mecanum4W.m
wheels_names = {'vorne_links', 'hinten_links', 'vorne_rechts', 'hinten_rechts',};
wheels = HebiLookup.newGroupFromNames(wheels_family, wheels_names); 
% Define new group with HEBI modules 

mobile_family = 'Mobile';
mobile_name = 'mobileIO2';
mobile =  HebiMobileIO.findDevice(mobile_family, mobile_name);
% Define new group with mobile IO app
% %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

cmd = CommandStruct();