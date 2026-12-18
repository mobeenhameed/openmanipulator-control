%% Add to Path Script

% Absolute path to the libraries on your system
dynamixel_library_path = getenv('DYNAMIXEL_SDK_ROOT');
if ~isfolder(dynamixel_library_path)
    error('Set DYNAMIXEL_SDK_ROOT to the DynamixelSDK checkout.');
end
%
% Add necessary folders and subfolders from the Dynamixel Library
addpath(genpath(dynamixel_library_path + "/c/include"));
addpath(dynamixel_library_path + "/c/build/linux64");
addpath(genpath(dynamixel_library_path + "/matlab"));
