#!/usr/bin/env python

import math
import matplotlib.pyplot as plt
import numpy as np

from data import *
from bag_reader import *


class Extractor(object):
    def __init__(self, file_path):
        # file_path = find_log_file()
        # open file, read mode
        self.__file_path = file_path

    def do(self):
        localize_outs = []
        
        timestamps, messages = read_from_topic(self.__file_path, '/localization/output', True)
        
        for msg in messages:
            header = msg['header']
            timestamp = header['timestamp_sec']
            local_localize_x = msg['local_localize_result']['position']['x']
            local_localize_y = msg['local_localize_result']['position']['y']
            local_localize_theta = msg['local_localize_result']['euler_ypr']['x']
            global_localize_x = msg['global_localize_result']['global_level']['mercator_x']
            global_localize_y = msg['global_localize_result']['global_level']['mercator_y']
            global_localize_theta = msg['global_localize_result']['global_level']['yaw']
            
            global_localize = Localize(global_localize_x, global_localize_y, global_localize_theta)
            local_localize = Localize(local_localize_x, local_localize_y, local_localize_theta)
            
            localize_out = LocalizeOut(timestamp, global_localize, local_localize)
            localize_outs.append(localize_out)
            

        return localize_outs


class Parser(object):
    def __init__(self, file):
        extractor = Extractor(file)
        self.__localize_outs = extractor.do()
        self.__global_origin = self.__localize_outs[0].global_localize()
        self.__local_origin = self.__localize_outs[0].local_localize()
        
        self.__global_localize_x = []
        self.__global_localize_y = []
        self.__global_localize_theta = []
        
        self.__local_localize_x = []
        self.__local_localize_y = []
        self.__local_localize_theta = []

    def do(self):
        plt.ion()
        self.__handle_localize_out()
        fig, axs = plt.subplots(2)
        
        axs[0].plot(self.__global_localize_x, self.__global_localize_y, label='global')
        axs[0].plot(self.__local_localize_x, self.__local_localize_y, label='local')
        axs[0].set_title('Position')
        axs[0].legend()
        
        axs[1].plot(np.linspace(0, 1, len(self.__global_localize_theta)), self.__global_localize_theta, label='global')
        axs[1].plot(np.linspace(0, 1, len(self.__local_localize_theta)), self.__local_localize_theta, label='local')
        axs[1].set_title('theta')
        axs[1].legend()
        
        plt.tight_layout()
        
        plt.show()
        plt.pause(2)
        input("Press Enter to continue...")
        
    def __rotate_local_localize(self, x, y):
        theta_error = self.__global_origin.theta()
        # print(theta_error)
        new_x = x * math.cos(theta_error) + y * math.sin(theta_error)
        new_y = y * math.cos(theta_error) - x * math.sin(theta_error)
        return [new_x, new_y]
        
            
    def __handle_localize_out(self):
        for localize_out in self.__localize_outs:
            global_localize = localize_out.global_localize()
            local_localize = localize_out.local_localize()
            [global_localize_x, global_localize_y, global_localize_theta] = self.__coordinate(global_localize, self.__global_origin)
            [local_localize_x, local_localize_y, local_localize_theta] = self.__coordinate(local_localize, self.__local_origin)
            [local_localize_x, local_localize_y] = self.__rotate_local_localize(local_localize_x, local_localize_y)
            
            self.__global_localize_x.append(global_localize_x)
            self.__global_localize_y.append(global_localize_y)
            self.__global_localize_theta.append(global_localize_theta)
        
            self.__local_localize_x.append(local_localize_x)
            self.__local_localize_y.append(local_localize_y)
            self.__local_localize_theta.append(local_localize_theta)
            
    def __coordinate(self, localize, origin):
        dx = localize.x() - origin.x()
        dy = localize.y() - origin.y()
        x = dx * math.cos(origin.theta()) + dy * math.sin(origin.theta())
        y = dy * math.cos(origin.theta()) - dx * math.sin(origin.theta())
        theta = self.__normalize_angle(localize.theta() - origin.theta())
        return [x, y, theta]
        
        
    def __normalize_angle(self, angle):
        a = math.fmod(angle + math.pi, 2.0 * math.pi)
        if a <= 0:
            a += 2.0 * math.pi
        return a - math.pi
    
    
def main():
    if (len(sys.argv) != 2):
        print('Usage: #ros2bag-convert xxx.db3')
        quit()
    file_url = argvs[1]
    parser = Parser(file_url)
    parser.do()
            

if __name__ == '__main__':
    main()