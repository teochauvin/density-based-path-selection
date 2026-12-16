from abc import ABC, abstractmethod
import numpy as np 

## TREE STRUCTURE
# 

class Node(ABC): 

    def __init__(self): 
        self._left_child:Node = None
        self._right_child:Node = None 
        self._middle_child:Node = None

    @classmethod
    def __repr__(self): 
        pass

    @classmethod 
    def search(self, point:float): 
        """ Returns the face id in which the point is lying. """
        pass  

    @classmethod
    def search_interval(self, interval:tuple[float, float,float,int]): 
        """ Returns all the intervals that cross interval. """
        pass 

    def compute_center(self, intervals) -> float: 
        """ Returns the center of the mean interval (both lower and upper bounds). """

        intervals_array = np.array(intervals)
        L = np.mean(intervals_array[:,0])
        U = np.mean(intervals_array[:,1])

        return (L+U)/2


class LRNode(Node): 

    def __init__(self, intervals:list[tuple[float, float, float,int]]): 
        super().__init__() 

        self.x_center = self.compute_center(intervals)

        # build child nodes 
        left = []
        right = []
        middle = []
        for it in intervals: 
            if it[1] < self.x_center: 
                left.append(it) 
            elif it[0] > self.x_center: 
                right.append(it)
            else: 
                middle.append(it)

        # left LRNode child 
        if len(right) == 1: 
            self._right_child = Leaf(right[0])
        elif len(right) > 1: 
            self._right_child = LRNode(right) 
        else: 
            self._right_child = Leaf([]) 

        # Right LRNode child 
        if len(left) == 1: 
            self._left_child = Leaf(left[0])
        elif len(left) > 1: 
            self._left_child = LRNode(left) 
        else: 
            self._left_child = Leaf([])

        # Middle child 
        if len(middle) > 0: 
            self._middle_child = MiddleNode(self.x_center, middle)
        else: 
            self._middle_child = Leaf([])


    def __repr__(self): 
        return f"Right:{self._right_child.__repr__()}\nLeft:{self._left_child.__repr__()}\nMiddle:{self._middle_child.__repr__()}\n\n"

    def search(self, point:float) -> list[tuple[float,float,float,int]]:
        """ Returns either left, middle or right solutions. """

        if point > self.x_center: 
            return self._right_child.search(point) + self._middle_child.search(point)
        elif point < self.x_center: 
            return self._left_child.search(point) + self._middle_child.search(point)
        else: 
            return self._middle_child.search(point) 
        






class MiddleNode(Node): 

    def __init__(self, x_center:float, intervals:list[tuple[float, float, float,int]]): 
        super().__init__() 

        self.x_center = x_center
        self.start_list = sorted(intervals, key=lambda x: x[0]) 
        self.end_list = sorted(intervals, key=lambda x: x[1], reverse=True) 

    def __repr__(self): 
        return f"{len(self.start_list)} intervals.\n"

    def search(self, point:float) -> list[tuple[float,float,float,int]]: 
        
        intervals = []
        if point > self.x_center: 

            for k in range(len(self.end_list)): 
                if self.end_list[k][1] > point: 
                    intervals.append(self.end_list[k])
                else: 
                    break 

        elif point < self.x_center: 

            for k in range(len(self.start_list)): 
                if self.start_list[k][0] < point: 
                    intervals.append(self.start_list[k])
                else: 
                    break 

        else: 
            intervals = self.start_list

        return intervals



class Leaf(Node): 

    def __init__(self, interval): 
        super().__init__()

        self._value = interval 

    def __repr__(self): 
        if len(self._value) == 2:  
            return f"Leaf. Interval = [{self._value[0]}, {self._value[1]}] of value {self._value[2]}\n"
        elif len(self._value) == 1: 
            return f"Leaf. Interval = [{self._value}] of value {self._value[2]}\n"
        else: 
            return f"Leaf. Empty\n"
    
    def search(self, point:float) -> list[tuple[float,float,float,int]]: 
        return [self._value]

## INTERVAL TREE
# 

class ITree: 

    def __init__(self, intervals:list[tuple[float, float, float,int]]):  

        self.root = LRNode(intervals)  

    def __repr__(self): 
        return f"{self.root.__repr__()}"

    def query(self, point:float): 

        # Search in the tree and return all concerned intervals 
        return self.root.search(point)



