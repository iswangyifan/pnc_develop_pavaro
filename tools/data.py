#!/usr/bin/env python

class Point2D(object):
    def __init__(self, x=0, y=0):
        self.__x = x
        self.__y = y
        
    def set_x(self, value):
        self.__x = value
        
    def set_y(self, value):
        self.__y = value
        
    def x(self):
        return self.__x
    
    def y(self):
        return self.__y
    
    def print(self):
        print("point: x= %f, y= %f" %(self.__x, self.__y))
    
class Localize(object):
    def __init__(self, x=0, y=0, theta=0):
        self.__x = x
        self.__y = y
        self.__theta = theta

    def x(self):
        return self.__x

    def y(self):
        return self.__y

    def theta(self):
        return self.__theta

    def set_x(self, value):
        self.__x = value

    def set_y(self, value):
        self.__y = value

    def set_theta(self, value):
        self.__theta = value
        
    def print(self):
        print("localize: x= %f, y= %f, theta= %f" %(self.__x, self.__y, self.__theta))
        
class Lane(object):
    def __init__(self, id=-1, center_line=[]):
        self.__id = -1
        self.__center_line = center_line
        
    def set_id(self, id):
        self.__id = id
        
    def set_center_line(self, center_line):
        self.__center_line = center_line
        
    def id(self):
        return self.__id
    
    def center_line(self):
        return self.__center_line
    
    def print(self):
        print("id: " %(self.__id))
        for point in self.__center_line:
            point.print()
            
class Emlanes(object):
    def __init__(self, timestamp=0, lanes=[], localize=Localize()):
        self.__timestamp = timestamp
        self.__lanes = lanes
        self.__localize = localize
        
    def set_timestamp(self, value):
        self.__timestamp = value
        
    def set_lanes(self, lanes):
        self.__lanes = lanes
        
    def set_localize(self, value):
        self.__localize = value
        
    def timestamp(self):
        return self.__timestamp
    
    def lanes(self):
        return self.__lanes
    
    def localize(self):
        return self.__localize
        
class LocalizeOut(object):
    def __init__(self, timestamp=0, global_localize=Localize(), local_localize=Localize()):
        self.__timestamp = timestamp
        self.__global_localize = global_localize
        self.__local_localize = local_localize
        
        
    def set_timestamp(self, value):
        self.__timestamp = value
    
    def set_global_localize(self, value):
        self.__global_localize = value
        
    def set_local_localize(self, value):
        self.__local_localize = value
        
    def timestamp(self):
        return self.__timestamp
    
    def global_localize(self):
        return self.__global_localize
    
    def local_localize(self):
        return self.__local_localize
    
    
class Line(object):
    def __init__(self, xs=[], ys=[], min_x=0, max_x=0, min_y=0, max_y=0):
        self.__xs = xs
        self.__ys = ys
        self.__min_x = min_x
        self.__max_x = max_x
        self.__min_y = min_y
        self.__max_y = max_y
        
    def set_xs(self, xs):
        self.__xs = xs
        
    def set_ys(self, ys):
        self.__ys = ys
        
        
    def xs(self):
        return self.__xs
    
    def ys(self):
        return self.__ys
    
    def set_min_x(self, value):
        self.__min_x = value
        
    def set_max_x(self, value):
        self.__max_x = value
        
    def set_min_y(self, value):
        self.__min_y = value
        
    def set_max_y(self, value):
        self.__max_y = value
        
    def min_x(self):
        return self.__min_x
        
    def max_x(self):
        return self.__max_x
        
    def min_y(self):
        return self.__min_y
        
    def max_y(self):
        return self.__max_y
        