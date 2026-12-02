//UPF - ACG - 2026_27
#include <iostream>
#include <algorithm>

#include "core/film.h"
#include "core/matrix4x4.h"
#include "core/ray.h"
#include "core/utils.h"
#include "core/scene.h"
#include "core/objloader.h" // <--- A�ADIDO: Incluir el loader de OBJs
#include "core/stats.h"     // <--- A�ADIDO: Incluir la librer�a de estad�sticas
#include "core/grid.h"      // <--- A�ADIDO: Regular Grid (1st Acceleration Structure)
#include "core/bvh.h"      // BVH (2nd Acceleration Structure)


#include "shapes/sphere.h"
#include "shapes/infiniteplan.h"
#include "shapes/triangle.h"

#include "cameras/ortographic.h"
#include "cameras/perspective.h"

#include "shaders/intersectionshader.h"
#include "shaders/depthshader.h"
#include "shaders/normalshader.h"
#include "shaders/whittedintegrator.h"
#include "shaders/hemisphericaldirectintegrator.h"
#include "shaders/areadirectintegrator.h"
#include "shaders/pathtracerintegrator.h"
#include "shaders/nexteventintegrator.h"



#include "materials/phong.h"
#include "materials/emissive.h"
#include "materials/mirror.h"
#include "materials/transmissive.h"

#include <chrono>

#include <random>

using namespace std::chrono;

typedef std::chrono::duration<double, std::milli> durationMs;

void buildSceneCornellBox2(Camera*& cam, Film*& film, 
    Scene myScene)
{
    /* **************************** */
/* Declare and place the camera */
/* **************************** */
    Matrix4x4 cameraToWorld = Matrix4x4::translate(Vector3D(0, 0, -3));
    double fovDegrees = 60;
    double fovRadians = Utils::degreesToRadians(fovDegrees);
    cam = new PerspectiveCamera(cameraToWorld, fovRadians, *film);

    /* ********* */
    /* Materials */
    /* ********* */
    Material* redDiffuse = new Phong(Vector3D(0.7, 0.2, 0.3), Vector3D(0, 0, 0), 100);
    Material* greenDiffuse = new Phong(Vector3D(0.2, 0.7, 0.3), Vector3D(0, 0, 0), 100);
    Material* greyDiffuse = new Phong(Vector3D(0.8, 0.8, 0.8), Vector3D(0, 0, 0), 100);
    Material* blueGlossy_20 = new Phong(Vector3D(0.2, 0.3, 0.5), Vector3D(0.8, 0.7, 0.5), 20);
    Material* blueGlossy_80 = new Phong(Vector3D(0.2, 0.3, 0.5), Vector3D(0.8, 0.7, 0.5), 80);
    Material* cyandiffuse = new Phong(Vector3D(0.2, 0.8, 0.8), Vector3D(0, 0, 0), 100);

    Material* emissive = new Emissive(Vector3D(25, 25, 25), Vector3D(0.5));

    //Task 5.3
    Material* mirror = new Mirror();
    //Task 5.4
    Material* transmissive = new Transmissive(0.7);


    /* ******* */
    /* Objects */
    /* ******* */
    double offset = 3.0;
    Matrix4x4 idTransform;
    // Construct the Cornell Box
    Shape* leftPlan = new InfinitePlan(Vector3D(-offset - 1, 0, 0), Vector3D(1, 0, 0), redDiffuse);
    Shape* rightPlan = new InfinitePlan(Vector3D(offset + 1, 0, 0), Vector3D(-1, 0, 0), greenDiffuse);
    Shape* topPlan = new InfinitePlan(Vector3D(0, offset, 0), Vector3D(0, -1, 0), greyDiffuse);
    Shape* bottomPlan = new InfinitePlan(Vector3D(0, -offset, 0), Vector3D(0, 1, 0), greyDiffuse);
    Shape* backPlan = new InfinitePlan(Vector3D(0, 0, 3 * offset), Vector3D(0, 0, -1), greyDiffuse);
    Shape* square_emissive = new Square(Vector3D(-1.0, 3.0, 3.0), Vector3D(2.0, 0.0, 0.0), Vector3D(0.0, 0.0, 2.0), Vector3D(0.0, -1.0, 0.0), emissive);

    myScene.AddObject(leftPlan);
    myScene.AddObject(rightPlan);
    myScene.AddObject(topPlan);
    myScene.AddObject(bottomPlan);
    myScene.AddObject(backPlan);
    myScene.AddObject(square_emissive); // this one is the area light source


    // Place the Spheres and square inside the Cornell Box
    double radius = 1;
    Matrix4x4 sphereTransform1;
    sphereTransform1 = Matrix4x4::translate(Vector3D(1.5, -offset + radius, 6));
    Shape* s1 = new Sphere(radius, sphereTransform1, blueGlossy_20);

    Matrix4x4 sphereTransform2;
    sphereTransform2 = Matrix4x4::translate(Vector3D(-1.5, -offset + 3 * radius, 4));
    Shape* s2 = new Sphere(radius, sphereTransform2, transmissive);

    Shape* square = new Square(Vector3D(offset + 0.999, -offset - 0.2, 3.0), Vector3D(0.0, 4.0, 0.0), Vector3D(0.0, 0.0, 2.0), Vector3D(-1.0, 0.0, 0.0), mirror);

    myScene.AddObject(s1);
    myScene.AddObject(s2);
    myScene.AddObject(square);
    PointLightSource* myPointLight = new PointLightSource(Vector3D(0, 2.5, 3.0), Vector3D(2.0));
    myScene.AddPointLight(myPointLight);
}


void buildSceneCornellBox(Camera*& cam, Film*& film,
    Scene myScene)
{
    /* **************************** */
/* Declare and place the camera */
/* **************************** */
    Matrix4x4 cameraToWorld = Matrix4x4::translate(Vector3D(0, 0, -3));
    double fovDegrees = 60;
    double fovRadians = Utils::degreesToRadians(fovDegrees);
    cam = new PerspectiveCamera(cameraToWorld, fovRadians, *film);

    /* ********* */
    /* Materials */
    /* ********* */
    Material* redDiffuse = new Phong(Vector3D(0.7, 0.2, 0.3), Vector3D(0, 0, 0), 100);
    Material* greenDiffuse = new Phong(Vector3D(0.2, 0.7, 0.3), Vector3D(0, 0, 0), 100);
    Material* greyDiffuse = new Phong(Vector3D(0.8, 0.8, 0.8), Vector3D(0, 0, 0), 100);      
    Material* blueGlossy_20 = new Phong(Vector3D(0.2, 0.3, 0.5), Vector3D(0.8, 0.7, 0.5), 20);
    Material* blueGlossy_80 = new Phong(Vector3D(0.2, 0.3, 0.5), Vector3D(0.8, 0.7, 0.5), 80);
    Material* cyandiffuse = new Phong(Vector3D(0.2, 0.8, 0.8), Vector3D(0, 0, 0), 100);

    //Task 5.3
    Material* mirror = new Mirror();
    //Task 5.4
    Material* transmissive = new Transmissive(0.7); // try out different mu_t


    /* ******* */
    /* Objects */
    /* ******* */
    double offset = 3.0;
    Matrix4x4 idTransform;
    // Construct the Cornell Box
    Shape* leftPlan = new InfinitePlan(Vector3D(-offset - 1, 0, 0), Vector3D(1, 0, 0), redDiffuse);
    Shape* rightPlan = new InfinitePlan(Vector3D(offset + 1, 0, 0), Vector3D(-1, 0, 0), greenDiffuse);
    Shape* topPlan = new InfinitePlan(Vector3D(0, offset, 0), Vector3D(0, -1, 0), greyDiffuse);
    Shape* bottomPlan = new InfinitePlan(Vector3D(0, -offset, 0), Vector3D(0, 1, 0), greyDiffuse);
    Shape* backPlan = new InfinitePlan(Vector3D(0, 0, 3 * offset), Vector3D(0, 0, -1), greyDiffuse);

    myScene.AddObject(leftPlan);
    myScene.AddObject(rightPlan);
    myScene.AddObject(topPlan);
    myScene.AddObject(bottomPlan);
    myScene.AddObject(backPlan);


    // Place the Spheres and square inside the Cornell Box
    double radius = 1;         
    Matrix4x4 sphereTransform1;
    sphereTransform1 = Matrix4x4::translate(Vector3D(1.5, -offset + radius, 6));
    Shape* s1 = new Sphere(radius, sphereTransform1, blueGlossy_20); 

    Matrix4x4 sphereTransform2;
    sphereTransform2 = Matrix4x4::translate(Vector3D(-1.5, -offset + 3*radius, 4));
    Shape* s2 = new Sphere(radius, sphereTransform2, transmissive); // change to transmissive

    Shape* square = new Square(Vector3D(offset + 0.999, -offset-0.2, 3.0), Vector3D(0.0, 4.0, 0.0), Vector3D(0.0, 0.0, 2.0), Vector3D(-1.0, 0.0, 0.0), mirror); // change cyandiffuse for mirror

    myScene.AddObject(s1);
    myScene.AddObject(s2);
    myScene.AddObject(square);

    PointLightSource* myPointLight = new PointLightSource(Vector3D(0, 2.5, 3.0), Vector3D(2.0)); // 2.5
    //PointLightSource* myPointLight = new PointLightSource(Vector3D(0, 0.0, 3.0), Vector3D(10.0)); // move light source to show impact of li
    myScene.AddPointLight(myPointLight);

}


void buildSceneSphere(Camera*& cam, Film*& film,
    Scene myScene)
{
    /* **************************** */
      /* Declare and place the camera */
      /* **************************** */
      // By default, this gives an ID transform
      //  which means that the camera is located at (0, 0, 0)
      //  and looking at the "+z" direction
    Matrix4x4 cameraToWorld;
    double fovDegrees = 60;
    double fovRadians = Utils::degreesToRadians(fovDegrees);
    cam = new PerspectiveCamera(cameraToWorld, fovRadians, *film);


    /* ************************** */
    /* DEFINE YOUR MATERIALS HERE */
    /* ************************** */
    Material* green_100 = new Phong(Vector3D(0.2, 0.7, 0.3), Vector3D(0.2, 0.6, 0.2), 50);

    // Define and place a sphere
    Matrix4x4 sphereTransform1;
    sphereTransform1 = sphereTransform1.translate(Vector3D(-1.25, 0.5, 4.0));
    Shape* s1 = new Sphere(1.0, sphereTransform1, green_100);

    // Define and place a sphere
    Matrix4x4 sphereTransform2;
    sphereTransform2 = sphereTransform2.translate(Vector3D(1.25, 0.0, 6));
    Shape* s2 = new Sphere(1.25, sphereTransform2, green_100);

    // Define and place a sphere
    Matrix4x4 sphereTransform3;
    sphereTransform3 = sphereTransform3.translate(Vector3D(1.0, -0.75, 3.5));
    Shape* s3 = new Sphere(0.25, sphereTransform3, green_100);

    // Store the objects in the object list
    myScene.AddObject(s1);
    myScene.AddObject(s2);
    myScene.AddObject(s3);
   
}

// <--- A�ADIDO: NUEVA ESCENA PARA PROBAR EL OBJ
void buildSceneCornellBoxMesh(Camera*& cam, Film*& film, Scene myScene)
{
    // Camara: igual que en Cornell Box 2 (en z=-3, mirando hacia +z)
    Matrix4x4 cameraToWorld = Matrix4x4::translate(Vector3D(0, 0, -3));
    double fovRadians = Utils::degreesToRadians(60);
    cam = new PerspectiveCamera(cameraToWorld, fovRadians, *film);

    // Materiales
    Material* redDiffuse = new Phong(Vector3D(0.7, 0.2, 0.3), Vector3D(0, 0, 0), 100);
    Material* greenDiffuse = new Phong(Vector3D(0.2, 0.7, 0.3), Vector3D(0, 0, 0), 100);
    Material* greyDiffuse = new Phong(Vector3D(0.8, 0.8, 0.8), Vector3D(0, 0, 0), 100);
    Material* emissive = new Emissive(Vector3D(25, 25, 25), Vector3D(0.5));

    // Naranja claro, difuso: muy distinto del fondo (negro) y de las paredes
    // (rojo / verde / gris). NO usar un material Emissive ni Transmissive aqui.
    Material* meshMaterial = new Phong(Vector3D(0.9, 0.5, 0.1), Vector3D(0, 0, 0), 100);

    // Cornell Box (igual que Cornell Box 2)
    double offset = 3.0;
    Shape* leftPlan = new InfinitePlan(Vector3D(-offset - 1, 0, 0), Vector3D(1, 0, 0), redDiffuse);
    Shape* rightPlan = new InfinitePlan(Vector3D(offset + 1, 0, 0), Vector3D(-1, 0, 0), greenDiffuse);
    Shape* topPlan = new InfinitePlan(Vector3D(0, offset, 0), Vector3D(0, -1, 0), greyDiffuse);
    Shape* bottomPlan = new InfinitePlan(Vector3D(0, -offset, 0), Vector3D(0, 1, 0), greyDiffuse);
    Shape* backPlan = new InfinitePlan(Vector3D(0, 0, 3 * offset), Vector3D(0, 0, -1), greyDiffuse);

    // Luz de area (Scene::AddObject crea el AreaLightSource porque el material es emisivo)
    Shape* square_emissive = new Square(Vector3D(-1.0, 3.0, 3.0), Vector3D(2.0, 0.0, 0.0),
        Vector3D(0.0, 0.0, 2.0), Vector3D(0.0, -1.0, 0.0), emissive);

    myScene.AddObject(leftPlan);
    myScene.AddObject(rightPlan);
    myScene.AddObject(topPlan);
    myScene.AddObject(bottomPlan);
    myScene.AddObject(backPlan);
    //myScene.AddObject(square_emissive);   // <-- esta es la luz que usa NEE

    // La malla.
    //   position   : centro del bounding box. Con targetSize 3 y y = -offset + 1.5
    //                el cubo queda APOYADO en el suelo (base en y = -3).
    //   z = 7      : lo suficientemente por detras de la luz (que ocupa z in [3,5])
    //                para que la cara frontal reciba luz. A z ~ 5 la luz queda
    //                casi en el plano de esa cara y el cubo sale casi negro.
    //   rotY = 25  : se ven dos caras en vez de una.
    const size_t numTriangles = loadOBJ("C:/Users/adria/Documents/GitHub/Acceleration_Structures_Ray_Tracing/res/cube.obj", meshMaterial, myScene,
        Vector3D(0.0, -offset + 1.5, 7.0),
        3.0,    // targetSize
        25.0);  // rotationYDegrees
    if (numTriangles == 0)
        std::cerr << "ERROR: la malla no se ha cargado (revisa la ruta de cube.obj)" << std::endl;

    // Igual que en Cornell Box 2 (la escena que ya renderizaba bien con NEE)
    PointLightSource* myPointLight = new PointLightSource(Vector3D(0, 2.5, 3.0), Vector3D(2.0));
    myScene.AddPointLight(myPointLight);
}


void buildSceneCornellBoxWithTriangles(Camera*& cam, Film*& film, Scene myScene, int num_triangles, int num_clusters = 0)
{
    // Camara: igual que en Cornell Box 2 (en z=-3, mirando hacia +z)
    Matrix4x4 cameraToWorld = Matrix4x4::translate(Vector3D(0, 0, -3));
    double fovRadians = Utils::degreesToRadians(60);
    cam = new PerspectiveCamera(cameraToWorld, fovRadians, *film);

    // Materiales
    Material* redDiffuse = new Phong(Vector3D(0.7, 0.2, 0.3), Vector3D(0, 0, 0), 100);
    Material* greenDiffuse = new Phong(Vector3D(0.2, 0.7, 0.3), Vector3D(0, 0, 0), 100);
    Material* greyDiffuse = new Phong(Vector3D(0.8, 0.8, 0.8), Vector3D(0, 0, 0), 100);
    Material* triangleMaterial = new Phong(Vector3D(0.9, 0.5, 0.1), Vector3D(0, 0, 0), 100);

    // Cornell Box
    double offset = 3.0;
    Shape* leftPlan = new InfinitePlan(Vector3D(-offset - 1, 0, 0), Vector3D(1, 0, 0), redDiffuse);
    Shape* rightPlan = new InfinitePlan(Vector3D(offset + 1, 0, 0), Vector3D(-1, 0, 0), greenDiffuse);
    Shape* topPlan = new InfinitePlan(Vector3D(0, offset, 0), Vector3D(0, -1, 0), greyDiffuse);
    Shape* bottomPlan = new InfinitePlan(Vector3D(0, -offset, 0), Vector3D(0, 1, 0), greyDiffuse);
    Shape* backPlan = new InfinitePlan(Vector3D(0, 0, 3 * offset), Vector3D(0, 0, -1), greyDiffuse);

    myScene.AddObject(leftPlan);
    myScene.AddObject(rightPlan);
    myScene.AddObject(topPlan);
    myScene.AddObject(bottomPlan);
    myScene.AddObject(backPlan);


    // Random number generator with a fixed seed (42) for reproducible tests
    std::mt19937 gen(41);

    double triRadius = 0.3; // Max distance from triangle center to each vertex
    double margin = triRadius + 0.1; // Keep triangles from clipping into walls

    // Safe bounds inside the Cornell Box
    std::uniform_real_distribution<double> distX(-offset - 1.0 + margin, offset + 1.0 - margin);
    std::uniform_real_distribution<double> distY(-offset + margin, offset - margin);
    std::uniform_real_distribution<double> distZ(2.0 + margin, 3.0 * offset - margin);

    // Local offset for each vertex around the center
    std::uniform_real_distribution<double> distOffset(-triRadius, triRadius);

    if (num_clusters <= 0) {
        // Uniform scattering
        for (int i = 0; i < num_triangles; i++) {
            Vector3D center(distX(gen), distY(gen), distZ(gen));

            Vector3D v0 = center + Vector3D(distOffset(gen), distOffset(gen), distOffset(gen));
            Vector3D v1 = center + Vector3D(distOffset(gen), distOffset(gen), distOffset(gen));
            Vector3D v2 = center + Vector3D(distOffset(gen), distOffset(gen), distOffset(gen));

            Shape* triangle = new Triangle(v0, v1, v2, triangleMaterial);
            myScene.AddObject(triangle);
        }
    } else {
        // Triangles scatter in clusters
        std::vector<Vector3D> centers;
        for (int c = 0; c < num_clusters; ++c)
            centers.push_back(Vector3D(distX(gen), distY(gen), distZ(gen)));

        double blobR = 0.3; // spread of triangles within one cluster
        std::uniform_real_distribution<double> inBlob(-blobR, blobR);
        for (int i = 0; i < num_triangles; i++) {
            Vector3D center = centers[i % num_clusters]
                            + Vector3D(inBlob(gen), inBlob(gen), inBlob(gen));

            Vector3D v0 = center + Vector3D(distOffset(gen), distOffset(gen), distOffset(gen));
            Vector3D v1 = center + Vector3D(distOffset(gen), distOffset(gen), distOffset(gen));
            Vector3D v2 = center + Vector3D(distOffset(gen), distOffset(gen), distOffset(gen));

            myScene.AddObject(new Triangle(v0, v1, v2, triangleMaterial));
        }
    }

    // Point light source because we want to run a fast shader such as WhittedIntegrator (direct light only)
    PointLightSource* myPointLight = new PointLightSource(Vector3D(0, 2.5, 3.0), Vector3D(2.0));
    myScene.AddPointLight(myPointLight);
}

void raytrace(Camera* &cam, Shader* &shader, Film* &film,
              std::vector<Shape*>* &objectsList, std::vector<LightSource*>* &lightSourceList)
{
    
    double my_PI = 0.0;
    double n_estimations = 0.0;
    unsigned int sizeBar = 40;

    size_t resX = film->getWidth();
    size_t resY = film->getHeight();

    // Main raytracing loop
    // Out-most loop invariant: we have rendered lin lines
    for(size_t lin=0; lin<resY; lin++)
    {
        // Show progression 
        double progress = (double)lin / double(resY);
        Utils::printProgress(progress);

        // Inner loop invariant: we have rendered col columns
        for(size_t col=0; col<resX; col++)
        {
            // Compute the pixel position in NDC
            double x = (double)(col + 0.5) / resX;
            double y = (double)(lin + 0.5) / resY;
            // Generate the camera ray
            Ray cameraRay = cam->generateRay(x, y);
            Vector3D pixelColor = Vector3D(0.0);

            // Compute ray color according to the used shader
            pixelColor += shader->computeColor(cameraRay, *objectsList, *lightSourceList);

            // Store the pixel color
            film->setPixelValue(col, lin, pixelColor);
        }
    }


}


//------------TASK 1---------------------//
void PaintImage(Film* film)
{
    unsigned int sizeBar = 40;

    size_t resX = film->getWidth();
    size_t resY = film->getHeight();

    // Main Image Loop
    for (size_t lin = 0; lin < resY; lin++)
    {
        // Show progression
        if (lin % (resY / sizeBar) == 0)
            std::cout << ".";

        for (size_t col = 0; col < resX; col++)
        { 
            //CHANGE...()
            //Vector3D random_color = Vector3D((double)rand() / RAND_MAX, (double)rand() / RAND_MAX, (double)rand() / RAND_MAX);            
            Vector3D random_color = Vector3D(col/float(resX), lin/float(resY), 0.0);

            film->setPixelValue(col,lin, random_color);
           
        }
    }
}

int main()
{
    std::string separator     = "\n----------------------------------------------\n";
    std::string separatorStar = "\n**********************************************\n";
    std::cout << separator << "RT-ACG - Ray Tracer for \"Advanced Computer Graphics\"" << separator << std::endl;

    // Create an empty film
    Film *film;
    film = new Film(720, 512);


    // Declare the shader
    Vector3D bgColor(0.0, 0.0, 0.0); // Background color (for rays which do not intersect anything)
    Vector3D intersectionColor(1,0,0);
    
    //First Assignment
    //Shader* shader = new IntersectionShader (intersectionColor, bgColor);
    //Shader* depthshader = new DepthShader (intersectionColor,7.5f, bgColor); //5.0f
    //Shader* normalshader = new NormalShader(bgColor);
    Shader* whittedintegrator = new WhittedIntegrator();
    //(... normal, whitted) ...

    //Lab2 Shaders
    Shader* hemisphericalshader = new HemisphericalDirectIllumintaionIntegrator(); // pass n_samples as a parameter (default 256)
    Shader* areashader = new AreaDirectIllumintaionIntegrator();
    Shader* pathtracershader = new PurePathTracerIntegrator();
    Shader* nexteventshader = new NextEventIntegrator();

  

    // Build the scene---------------------------------------------------------
    // 
    // Declare pointers to all the variables which describe the scene
    Camera* cam;
    Scene myScene;
    //Create Scene Geometry and Illumiantion
    //buildSceneSphere(cam, film, myScene); //Task 2,3,4;
    //buildSceneCornellBox(cam, film, myScene); //Task 5

    //buildSceneCornellBox2(cam, film, myScene); //Lab2

    // <--- A�ADIDO: Llamamos a la nueva escena de la malla
    //buildSceneMesh(cam, film, myScene);
    //buildSceneCornellBoxMesh(cam, film, myScene);

    // 0: regular grid // 1: BVH // other value: normal raytracing
    const int ACCEL_STRUCTURE = 0;
    // 0: uniform scattering // 1: triangles scatter in clusters
    const int SCATTERING_PATTERN = 0;

    if (SCATTERING_PATTERN == 0) {
        buildSceneCornellBoxWithTriangles(cam, film, myScene, 10000); // uniform scattering
    }
    else {
        buildSceneCornellBoxWithTriangles(cam, film, myScene, 10000, 5);
    }

    RegularGrid grid;
    BVH bvh;

    auto start_scene = high_resolution_clock::now();

    if (ACCEL_STRUCTURE == 0) {
        grid.build(*myScene.objectsList);
        Utils::setGrid(&grid);
        std::cout << "Acceleration structure: Regular Grid" << std::endl;
    }
    else if (ACCEL_STRUCTURE == 1) {
        bvh.build(*myScene.objectsList);
        Utils::setBVH(&bvh);
        std::cout << "Acceleration structure: BVH -> nodes: " << bvh.nodeCount()
                  << ", leaves: " << bvh.leafCount()
                  << ", max depth: " << bvh.maxDepth() << std::endl;
    }
    else {
        std::cout << "Acceleration structure: none (brute force)" << std::endl;
    }
    auto stop_scene = high_resolution_clock::now();

    float duration_sceneS = (durationMs(stop_scene - start_scene) / 1000.0).count();
    std::cout << "ACCELERATION_STRUCTURE_BUILD_TIME(s): " << duration_sceneS << std::endl;

    //---------------------------------------------------------------------------

    //Paint Image ONLY TASK 1
    //PaintImage(film);

    // Launch some rays! TASK 2,3,...  
    
    Stats::get().reset(); // <--- A�ADIDO: Resetea las estad�sticas antes de empezar a trazar rayos

    std::cout << "Number of Objects: " << myScene.objectsList->size() << std::endl;

    auto start = high_resolution_clock::now();
    raytrace(cam, whittedintegrator, film, myScene.objectsList, myScene.LightSourceList);
    auto stop = high_resolution_clock::now();

    // Save the final result to file
    std::cout << "\n\nSaving the result to file output.bmp\n" << std::endl;
    film->save();
    film->saveEXR();

    float durationS = (durationMs(stop - start) / 1000.0).count() ;
    std::cout <<  "FINAL_TIME(s): " << durationS << std::endl;

    Stats::get().print(); // <--- A�ADIDO: Imprime el resultado de las estad�sticas

    std::cout << "\n\n" << std::endl;
    return 0;
}

