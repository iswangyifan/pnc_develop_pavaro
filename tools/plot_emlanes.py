#!/usr/bin/env python

from bag_reader import *
from controller import Controller
from data import *
import math
import sys
import time

import matplotlib.pyplot as plt
from matplotlib import lines
from matplotlib import patches
import matplotlib.gridspec as mg
from matplotlib.widgets import Slider

plot_loop_hz = 10
plot_frame_num = 10

class Extractor(object):
    def __init__(self, file_path):
        # file_path = find_log_file()
        # open file, read mode
        self.__file_path = file_path

    def do(self):
        em_lanes_out = []
        
        timestamps, messages = read_from_topic(self.__file_path, '/perception/em/lanes', True)
        
        for msg in messages:
            header = msg['header']
            timestamp = header['timestamp_sec']
            lane_info = msg['lane_info']
            if len(lane_info) == 0:
                continue
            
            is_continue = False
            
            lanes = []
            for em_lane in lane_info:
                id = em_lane['lane_id']
                center_line = []
                
                pts_center = em_lane['pts_center']
                
                if len(pts_center) == 0:
                    is_continue = True
                    break
                
                for pt in pts_center:
                    x = pt['x']
                    y = pt['y']
                    point = Point2D(x, y)
                    center_line.append(point)
                    
                lane = Lane(id, center_line)
                lanes.append(lane)
                
            if is_continue:
                continue
                
            x = msg['localize_state']['x']
            y = msg['localize_state']['y']
            theta = msg['localize_state']['theta']
            # print(x, y, theta)
            localize = Localize(x, y, theta)
                
            em_lanes = Emlanes(timestamp, lanes, localize)
            em_lanes_out.append(em_lanes)
            
        return em_lanes_out
    
    
class Player(object):
    def __init__(self, num_of_frames):
        # slider
        self.__fist_plot = True
        self.__update = True
        self.__slider_val = 0.0

        self.__fig = plt.figure()
        grid = mg.GridSpec(7, 1)
        self.__ax_lanes = plt.subplot(grid[0:6, 0])
        self.__ax_slider = plt.subplot(grid[6, 0])
        # slider
        self.__ax_slider_factor = Slider(self.__ax_slider,
                                         'frame',
                                         1,
                                         num_of_frames,
                                         valinit=0,
                                         valstep=1)
        self.__ax_slider_factor.on_changed(self.update_ax_slider)

        self.draw_init_info()

        plt.ion()
        plt.tight_layout(pad=0.05)
        self.__fig.canvas.draw()
        plt.show()

    def get_figure_handle(self):
        return self.__fig

    def set_update(self, value):
        self.__update = value

    def draw_init_info(self):
        # set em lanes
        self.__ax_lanes.set_xlabel(r"$x(m)$")
        self.__ax_lanes.set_ylabel(r"$y(m)$")

    def update_ax_slider(self, val):
        self.__slider_val = self.__ax_slider_factor.val

    def get_slider_val(self):
        return self.__slider_val

    def set_slider_val(self, value):
        self.__ax_slider_factor.set_val(value)

    def update_draw(self, em_lanes):
        
        x_limits = self.__ax_lanes.get_xlim()
        y_limits = self.__ax_lanes.get_ylim()
        
        while len(self.__ax_lanes.lines) > 0:
            self.__ax_lanes.lines[-1].remove()
            
        min_x = sys.float_info.max
        max_x = sys.float_info.min
                
        min_y = sys.float_info.max
        max_y = sys.float_info.min
            
        for lane in em_lanes:
            center_lane = lines.Line2D(lane.xs(), lane.ys())
            self.__ax_lanes.add_line(center_lane)
            
            min_x = min(min_x, lane.min_x())
            max_x = max(max_x, lane.max_x())
            min_y = min(min_y, lane.min_y())
            max_y = max(max_y, lane.max_y())
        if not self.__update:
            self.__ax_lanes.set_xlim(x_limits)
            self.__ax_lanes.set_ylim(y_limits)
        else:
            self.__ax_lanes.set_xlim([min_x, max_x])
            self.__ax_lanes.set_ylim([min_y, max_y])
        
        if self.__fist_plot:
            self.__ax_lanes.set_xlim([min_x, max_x])
            self.__ax_lanes.set_ylim([min_y, max_y])
            self.__fist_plot = False
            
        for line in self.__ax_lanes.lines:
            self.__ax_lanes.draw_artist(line)
            
        self.__fig.canvas.blit(self.__ax_lanes.bbox)
        self.__fig.canvas.flush_events()



class Parser(object):
    def __init__(self, file):
        extractor = Extractor(file)
        self.__orign_em_lanes = extractor.do()
        self.__multi_frame_lines = self.__handle_orign_lanes()
        self.__num_of_frames = len(self.__multi_frame_lines)
        
        self.__player = Player(self.__num_of_frames)
        self.__controller = Controller(self.__player.get_figure_handle(), self.__num_of_frames)

    def do(self):
        last_index_of_frame = -1
        index_of_frame = 0
        while index_of_frame <= self.__num_of_frames:
            # unit: s
            start_time = time.time()
            # get data
            lines = self.__lines(index_of_frame)
            # debug print

            # display
            is_update = self.__controller.get_is_update_ax_lim()
            is_update = not (index_of_frame == last_index_of_frame)
            last_index_of_frame = index_of_frame
            self.__player.set_update(is_update)
            self.__player.update_draw(lines)
            # update index of frame to display
            step = self.__controller.do()
            # slider
            slider_frame = int(self.__player.get_slider_val() - 1)
            if index_of_frame != slider_frame:
                index_of_frame = slider_frame
            else:
                index_of_frame += step
            # keep in loop for plot and keyboard control
            index_of_frame = min(index_of_frame, self.__num_of_frames - 1)
            index_of_frame = max(index_of_frame, 0)
            self.__player.set_slider_val(index_of_frame + 1)
            
            # control frequency as planning module
            interval = 1.0 / plot_loop_hz - (time.time() - start_time)
            if interval > 1e-6:
                time.sleep(interval)
            # whether close figure
            if self.__controller.close():
                break
            
    def __handle_orign_lanes(self):
        multi_frame_lines = []
        for em_lane in self.__orign_em_lanes:
            lanes = em_lane.lanes()
            localize = em_lane.localize()
            lines = []
            for lane in lanes:
                
                xs = []
                ys = []
                
                min_x = sys.float_info.max
                max_x = sys.float_info.min
                
                min_y = sys.float_info.max
                max_y = sys.float_info.min
                for pt in lane.center_line():
                    [x, y] = [pt.x(), pt.y()]
                    [x, y] = self.__transform_local(localize, pt)
                    xs.append(x)
                    ys.append(y)
                    
                    min_x = min(min_x, x)
                    max_x = max(max_x, x)
                    min_y = min(min_y, y)
                    max_y = max(max_y, y)
                    
                line = Line(xs, ys, min_x, max_x, min_y, max_y)
                lines.append(line)
            multi_frame_lines.append(lines)
            
        return multi_frame_lines
                    
                    
    def __transform_local(self, loc, pt):
        dx = pt.x() * math.cos(loc.theta()) - pt.y() * math.sin(loc.theta())
        dy = pt.y() * math.cos(loc.theta()) + pt.x() * math.sin(loc.theta())
        
        x = loc.x() + dx
        y = loc.y() + dy
        
        return [x, y]
    
    def __lines(self, index):
        lines = []
        start_index = max(0, index - plot_frame_num + 1)
        loc = self.__orign_em_lanes[index].localize()
        for i in range(start_index, index + 1):
            for line in self.__multi_frame_lines[i]:
                # lines.append(self.__transform_line_to_vechicle(loc, line))
                lines.append(line)
        
        lines = self.__roate(lines)
                
        return lines
    
    def __roate(self, lines):
        angle = 0
        num = len(lines)
        for line in lines:
            angle = angle + self.__angle(line)
        angle = angle / num
        
        new_lines = []
        for line in lines:
            new_xs = []
            new_ys = []
            min_x = sys.float_info.max
            max_x = sys.float_info.min
            min_y = sys.float_info.max
            max_y = sys.float_info.min
            
            num_of_pts = len(line.xs())
            # print(num_of_pts)
            i = 0
            while i < num_of_pts:
                dx = line.xs()[i]
                dy = line.ys()[i]
                new_x = dx * math.cos(angle) + dy * math.sin(angle)
                new_y = dy * math.cos(angle) - dx * math.sin(angle)
                new_xs.append(new_x)
                new_ys.append(new_y)
                
                min_x = min(min_x, new_x)
                max_x = max(max_x, new_x)
                min_y = min(min_y, new_y)
                max_y = max(max_y, new_y)
                    
                i = i + 1
            new_line = Line(new_xs, new_ys, min_x, max_x, min_y, max_y)
            new_lines.append(new_line)
        return new_lines
        
            
    def __angle(self, line):
        x1 = line.xs()[0]
        y1 = line.ys()[0]
        
        x2 = line.xs()[-1]
        y2 = line.ys()[-1]
        
        angle = math.atan2(y2 - y1, x2 - x1)
        return angle
    
    def __transform_line_to_vechicle(self, loc, line):
        x = loc.x()
        y = loc.y()
        theta = loc.theta()
        new_xs = []
        new_ys = []
        min_x = sys.float_info.max
        max_x = sys.float_info.min
        min_y = sys.float_info.max
        max_y = sys.float_info.min
                
        num_of_pts = len(line.xs())
        i = 0
        while i < num_of_pts:
            dx = line.xs()[i] - x
            dy = line.ys()[i] - y
            new_x = dx * math.cos(theta) + dy * math.sin(theta)
            new_y = dy * math.cos(theta) - dx * math.sin(theta)
            new_xs.append(new_x)
            new_ys.append(new_y)
                
            min_x = min(min_x, new_x)
            max_x = max(max_x, new_x)
            min_y = min(min_y, new_y)
            max_y = max(max_y, new_y)
                    
            i = i + 1
        # print(min_x, max_x, min_y, max_y)
        new_line = Line(new_xs, new_ys, min_x, max_x, min_y, max_y)
        return new_line
    
    def __transform_vehicle(self, loc, multi_frame_lines):
        new_multi_frame_lines = []
        x = loc.x()
        y = loc.y()
        theta = loc.theta()
        for lines in multi_frame_lines:
            new_lines = []
            for line in lines:
                new_xs = []
                new_ys = []
                min_x = sys.float_info.max
                max_x = sys.float_info.min
                min_y = sys.float_info.max
                max_y = sys.float_info.min
                
                num_of_pts = len(line.xs())
                i = 0
                while i < num_of_pts:
                    dx = line.xs()[i] - x
                    dy = line.ys()[i] - y
                    new_x = dx * math.cos(theta) + dy * math.sin(theta)
                    new_y = dy * math.cos(theta) - dx * math.sin(theta)
                    new_xs.append(new_x)
                    new_ys.append(new_y)
                
                    min_x = min(min_x, new_x)
                    max_x = max(max_x, new_x)
                    min_y = min(min_y, new_y)
                    max_y = max(max_y, new_y)
                    
                    i = i + 1
                # print(min_x, max_x, min_y, max_y)
                new_line = Line(new_xs, new_ys, min_x, max_x, min_y, max_y)
                new_lines.append(new_line)
                
        new_multi_frame_lines.append(new_lines)
            
        return new_multi_frame_lines
            
            
            
def main():
    if (len(sys.argv) != 2):
        print('Usage: #ros2bag-convert xxx.db3')
        quit()
    file_url = argvs[1]
    parser = Parser(file_url)
    parser.do()   
        
        
if __name__ == '__main__':
    main()
