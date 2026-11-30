#include "utils.h"
#include "grid.h"
#include "bvh.h"

const RegularGrid* Utils::activeGrid = nullptr;   // definición del miembro estático

Utils::Utils()
{ }

const BVH* Utils::activeBVH = nullptr;

double Utils::degreesToRadians(double degrees)
{
    return degrees * M_PI / 180.0;
}



bool Utils::hasIntersection(const Ray& cameraRay, const std::vector<Shape*>& objectsList) //or Shadow Ray
{
    STAT_INC(shadowRays);          // <-- nueva primera línea
    if (activeBVH != nullptr)
        return activeBVH->hasIntersection(cameraRay);
    if (activeGrid != nullptr)
        return activeGrid->hasIntersection(cameraRay);

    // For each object on the scene...
    for(size_t objIndex = 0; objIndex < objectsList.size(); objIndex ++)
    {
          // Get the current object
          const Shape *obj = objectsList.at(objIndex);
          if (obj->rayIntersectP(cameraRay))
              return true;
    }   

    return false;
}



bool Utils::getClosestIntersection(const Ray& cameraRay, const std::vector<Shape*>& objectsList, Intersection& its) //or Closest Hit Ray
{
    STAT_INC(closestHitRays);      // <-- nueva primera línea
    if (activeBVH != nullptr)
        return activeBVH->getClosestIntersection(cameraRay, its);
    if (activeGrid != nullptr)
        return activeGrid->getClosestIntersection(cameraRay, its);

    //std::cout << "Need to implement the function Utils::getClosestIntersection() in the file utils.cpp" << std::endl;

    bool hasIntersection = false;

    for (size_t objIndex = 0; objIndex < objectsList.size(); objIndex++)
    {
        // Get the current object
        const Shape* obj = objectsList.at(objIndex);
        if (obj->rayIntersect(cameraRay, its))
            hasIntersection =  true;
    }
    return hasIntersection;
}

double interpolate(double val, double y0, double x0, double y1, double x1 )
{
    return (val-x0)*(y1-y0)/(x1-x0) + y0;
}

double getRed(double value)
{
    if (value > 0.5)
        return interpolate( value, 0.0, 0.5, 1.0, 1.0 );
    else
        return 0.0;
}

double getGreen(double value)
{
    if (value < 0.25)
        return 0.0;
    else if (value < 0.5)
        return interpolate(value, 0.0, 0.25, 1, 0.5);
    else if (value < 0.75)
        return interpolate(value, 1, 0.5, 0, 0.75);
    else
        return 0;
}

double getBlue(double value)
{
    if (value < 0.5)
        return interpolate(value, 1.0, 0.0, 0.0, 0.5);
    else
        return 0;
}


Vector3D Utils::scalarToRGB(double scalar)
{
    return Vector3D( getRed(scalar),
                getGreen(scalar),
                getBlue(scalar) );
}

Vector3D Utils::computeReflectionDirection(const Vector3D &Direction, const Vector3D &normal)
{
    // Compute the perfect reflection direction FILL(...) [OPTIONAL]
    Vector3D wr = 2.0f*dot(normal, Direction) * normal - Direction;
    return wr;
}