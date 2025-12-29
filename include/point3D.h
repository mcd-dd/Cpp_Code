#ifndef POINT_3D_H
#define POINT_3D_H

#include <math.h>
#include <memory>
// Class providing point object with x and y fields
class Point3D
{
  public:
  
    float x;
    float y;
    float z;

    // Operator Overloading "" operator
    Point3D operator + (Point3D const &obj) 
    { 
        Point3D p; 
        p.x = x + obj.x; 
        p.y = y + obj.y;
        p.z = z + obj.z;
        return p;
    }

    // Operator Overloading "-" operator
	Point3D operator - (Point3D const &obj) 
    { 
        Point3D p; 
        p.x = x - obj.x; 
        p.y = y - obj.y;
        p.z = z - obj.z;
        return p; 
    }

    // Operator Overloading "/" operator
   	Point3D operator / (float const &obj) 
    { 
        Point3D p;
        p.x = x /obj; 
        p.y = y /obj;
        p.z = z /obj;
        return p;
    }

    // Operator Overloading "*" operator
    Point3D operator * (float const &obj) 
    { 
        Point3D p;
        p.x = x * obj; 
        p.y = y * obj;
        p.z = z * obj;
        return p;
    }
	
    // Operator Overloading "=" operator
    Point3D operator = (Point3D const &obj) 
    { 
        Point3D p;
        p.x = obj.x; 
        p.y = obj.y;
        p.z = obj.z;
        return p;
    }

    // Function to take norm of the point
    float norm()
    { 
        return sqrt(x*x+y*y+z*z);
    } 

};

#endif