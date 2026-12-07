#include <iostream>
#include <fstream>
#include <vector>
#include <string>
#include <cmath>
#include <clocale>
#include <algorithm>
#include <GL/freeglut.h>

// Структуры
struct Vertex {
    float x, y, z;
};

struct Triangle {
    int v1, v2, v3;
    Vertex normal;
};

// Глобальные данные (новая память после триангуляции)
std::vector<Vertex>   vertices;
std::vector<Triangle> triangles;

float angleX = 20.0f;
float angleY = -30.0f;
float zoom = -150.0f;
bool  wireframeMode = false;

int  lastMouseX = 0;
int  lastMouseY = 0;
bool isDragging = false;

//  Вспомогательная функция
Vertex calculateNormal(const Vertex& p1, const Vertex& p2, const Vertex& p3)
{
    Vertex u = { p2.x - p1.x, p2.y - p1.y, p2.z - p1.z };
    Vertex v = { p3.x - p1.x, p3.y - p1.y, p3.z - p1.z };

    Vertex n;
    n.x = u.y * v.z - u.z * v.y;
    n.y = u.z * v.x - u.x * v.z;
    n.z = u.x * v.y - u.y * v.x;

    float length = std::sqrt(n.x * n.x + n.y * n.y + n.z * n.z);
    if (length > 1e-6f) {
        n.x /= length;
        n.y /= length;
        n.z /= length;
    }
    else {
        n = { 0.0f, 0.0f, 1.0f };
    }
    return n;
}

// 1. Только чтение файла
bool ReadDepthMap(const std::string& filename,
    std::vector<double>& depthData,
    int& width,
    int& height)
{
    std::ifstream file(filename, std::ios::binary);
    if (!file.is_open()) {
        std::cerr << "[Error] Cannot open file: " << filename << std::endl;
        return false;
    }

    // В файлах лабораторной Height и Width записаны как double
    double dHeight = 0.0;
    double dWidth = 0.0;
    file.read(reinterpret_cast<char*>(&dHeight), sizeof(double));
    file.read(reinterpret_cast<char*>(&dWidth), sizeof(double));

    height = static_cast<int>(dHeight);
    width = static_cast<int>(dWidth);

    if (height <= 1 || width <= 1) {
        std::cerr << "[Error] Invalid dimensions: " << width << "x" << height << std::endl;
        return false;
    }

    size_t totalElements = static_cast<size_t>(height) * static_cast<size_t>(width);
    depthData.resize(totalElements);

    file.read(reinterpret_cast<char*>(depthData.data()), totalElements * sizeof(double));
    file.close();

    if (file.gcount() != static_cast<std::streamsize>(totalElements * sizeof(double))) {
    }

    std::cout << "Loaded depth map: " << width << " x " << height << std::endl;
    return true;
}

// 2. Триангуляция
// Берёт данные из памяти depthData и создаёт новую память: vertices + triangles
bool BuildMesh(const std::vector<double>& depthData, int width, int height)
{
    vertices.clear();
    triangles.clear();

    // Подсчёт среднего Z для центрирования
    double sumZ = 0.0;
    int validPoints = 0;
    for (double z : depthData) {
        if (z > 1e-4) {
            sumZ += z;
            validPoints++;
        }
    }

    if (validPoints == 0) {
        std::cerr << "[Error] No non-zero points found." << std::endl;
        return false;
    }

    float avgZ = static_cast<float>(sumZ / validPoints);
    zoom = -static_cast<float>(std::max(width, height)) * 1.3f;

    // Индексы: -1 означает, что точка невалидна (глубина ≈ 0)
    std::vector<int> vertexIndices(depthData.size(), -1);

    // Создание вершин только для ненулевых точек
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            double z = depthData[static_cast<size_t>(y) * width + x];
            if (z > 1e-4) {
                Vertex v;
                v.x = static_cast<float>(x - width / 2.0);
                v.y = static_cast<float>(height / 2.0 - y);
                v.z = static_cast<float>(z) - avgZ;

                vertexIndices[static_cast<size_t>(y) * width + x] = static_cast<int>(vertices.size());
                vertices.push_back(v);
            }
        }
    }

    // Триангуляция квадов (с обработкой неполных случаев)
    for (int y = 0; y < height - 1; ++y) {
        for (int x = 0; x < width - 1; ++x) {
            int i1 = vertexIndices[static_cast<size_t>(y) * width + x];
            int i2 = vertexIndices[static_cast<size_t>(y) * width + (x + 1)];
            int i3 = vertexIndices[static_cast<size_t>(y + 1) * width + x];
            int i4 = vertexIndices[static_cast<size_t>(y + 1) * width + (x + 1)];

            // Полный квад
            if (i1 != -1 && i2 != -1 && i3 != -1 && i4 != -1) {
                triangles.push_back({ i1, i3, i2, calculateNormal(vertices[i1], vertices[i3], vertices[i2]) });
                triangles.push_back({ i2, i3, i4, calculateNormal(vertices[i2], vertices[i3], vertices[i4]) });
            }
            // Частичные случаи (когда одна точка отсутствует)
            else if (i1 != -1 && i3 != -1 && i2 != -1) {
                triangles.push_back({ i1, i3, i2, calculateNormal(vertices[i1], vertices[i3], vertices[i2]) });
            }
            else if (i2 != -1 && i3 != -1 && i4 != -1) {
                triangles.push_back({ i2, i3, i4, calculateNormal(vertices[i2], vertices[i3], vertices[i4]) });
            }
            else if (i1 != -1 && i3 != -1 && i4 != -1) {
                triangles.push_back({ i1, i3, i4, calculateNormal(vertices[i1], vertices[i3], vertices[i4]) });
            }
            else if (i1 != -1 && i4 != -1 && i2 != -1) {
                triangles.push_back({ i1, i4, i2, calculateNormal(vertices[i1], vertices[i4], vertices[i2]) });
            }
        }
    }

    std::cout << "Vertices: " << vertices.size() << ", Triangles: " << triangles.size() << std::endl;
    return true;
}

// 3. Экспорт в PLY (из новой памяти)
bool ExportToPLY(const std::string& filename)
{
    std::setlocale(LC_NUMERIC, "C");

    std::ofstream out(filename);
    if (!out.is_open()) {
        std::cerr << "[Error] Cannot create file: " << filename << std::endl;
        return false;
    }

    out << "ply\n";
    out << "format ascii 1.0\n";
    out << "comment Exported by DepthMap Converter (Variant 13)\n";
    out << "element vertex " << vertices.size() << "\n";
    out << "property float x\n";
    out << "property float y\n";
    out << "property float z\n";
    out << "element face " << triangles.size() << "\n";
    out << "property list uchar int vertex_indices\n";
    out << "end_header\n";

    for (const auto& v : vertices) {
        out << v.x << " " << v.y << " " << v.z << "\n";
    }

    for (const auto& t : triangles) {
        out << "3 " << t.v1 << " " << t.v2 << " " << t.v3 << "\n";
    }

    out.close();
    std::cout << "Exported to: " << filename << std::endl;
    return true;
}

void initOpenGL()
{
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_LIGHTING);
    glEnable(GL_LIGHT0);
    glEnable(GL_COLOR_MATERIAL);
    glEnable(GL_NORMALIZE);

    glLightModeli(GL_LIGHT_MODEL_TWO_SIDE, GL_TRUE);

    GLfloat lightPos[] = { 150.0f, 150.0f, 300.0f, 1.0f };
    GLfloat lightAmbient[] = { 0.25f, 0.25f, 0.25f, 1.0f };
    GLfloat lightDiffuse[] = { 0.85f, 0.85f, 0.85f, 1.0f };

    glLightfv(GL_LIGHT0, GL_POSITION, lightPos);
    glLightfv(GL_LIGHT0, GL_AMBIENT, lightAmbient);
    glLightfv(GL_LIGHT0, GL_DIFFUSE, lightDiffuse);

    glClearColor(0.14f, 0.15f, 0.18f, 1.0f);
}

void display()
{
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    glLoadIdentity();

    glTranslatef(0.0f, 0.0f, zoom);
    glRotatef(angleX, 1.0f, 0.0f, 0.0f);
    glRotatef(angleY, 0.0f, 1.0f, 0.0f);

    if (wireframeMode) {
        glPolygonMode(GL_FRONT_AND_BACK, GL_LINE);
        glDisable(GL_LIGHTING);
        glColor3f(0.2f, 0.9f, 0.4f);
    }
    else {
        glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
        glEnable(GL_LIGHTING);
        glColor3f(0.35f, 0.65f, 0.95f);
    }

    glBegin(GL_TRIANGLES);
    for (const auto& t : triangles) {
        glNormal3f(t.normal.x, t.normal.y, t.normal.z);
        glVertex3f(vertices[t.v1].x, vertices[t.v1].y, vertices[t.v1].z);
        glVertex3f(vertices[t.v2].x, vertices[t.v2].y, vertices[t.v2].z);
        glVertex3f(vertices[t.v3].x, vertices[t.v3].y, vertices[t.v3].z);
    }
    glEnd();

    glutSwapBuffers();
}

void reshape(int w, int h)
{
    if (h == 0) h = 1;
    glViewport(0, 0, w, h);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    gluPerspective(45.0, static_cast<double>(w) / h, 0.1, 5000.0);
    glMatrixMode(GL_MODELVIEW);
}

void specialKeys(int key, int, int)
{
    switch (key) {
    case GLUT_KEY_UP:    angleX -= 5.0f; break;
    case GLUT_KEY_DOWN:  angleX += 5.0f; break;
    case GLUT_KEY_LEFT:  angleY -= 5.0f; break;
    case GLUT_KEY_RIGHT: angleY += 5.0f; break;
    }
    glutPostRedisplay();
}

void keyboard(unsigned char key, int, int)
{
    switch (key) {
    case '+': case '=': zoom += 15.0f; break;
    case '-': case '_': zoom -= 15.0f; break;
    case 'w': case 'W': wireframeMode = !wireframeMode; break;
    case 'r': case 'R': angleX = 20.0f; angleY = -30.0f; break;
    case 27: exit(0); break;
    }
    glutPostRedisplay();
}

void mouseButton(int button, int state, int x, int y)
{
    if (button == GLUT_LEFT_BUTTON) {
        if (state == GLUT_DOWN) {
            isDragging = true;
            lastMouseX = x;
            lastMouseY = y;
        }
        else {
            isDragging = false;
        }
    }
    else if (button == 3 && state == GLUT_DOWN) { 
        zoom += 15.0f;
        glutPostRedisplay();
    }
    else if (button == 4 && state == GLUT_DOWN) { 
        zoom -= 15.0f;
        glutPostRedisplay();
    }
}

void mouseMotion(int x, int y)
{
    if (isDragging) {
        angleY += (x - lastMouseX) * 0.5f;
        angleX += (y - lastMouseY) * 0.5f;
        lastMouseX = x;
        lastMouseY = y;
        glutPostRedisplay();
    }
}

int main(int argc, char** argv)
{
    const std::string inputFilename = "DepthMap_13.dat";   // файл варианта 13
    const std::string outputFilename = "output_variant13.ply";

    // ----- Конвейер по требованиям преподавателя -----

    // 1. Только чтение → память depthData
    std::vector<double> depthData;
    int width = 0, height = 0;
    if (!ReadDepthMap(inputFilename, depthData, width, height)) {
        system("pause");
        return 1;
    }

    // 2. Триангуляция → новая память (vertices + triangles)
    if (!BuildMesh(depthData, width, height)) {
        system("pause");
        return 1;
    }

    // 3. Экспорт из новой памяти
    if (!ExportToPLY(outputFilename)) {
        system("pause");
        return 1;
    }

    // 4. Визуализация из новой памяти
    glutInit(&argc, argv);
    glutInitDisplayMode(GLUT_DOUBLE | GLUT_RGB | GLUT_DEPTH);
    glutInitWindowSize(900, 700);
    glutCreateWindow("Lab 3: Depth Map to PLY (Variant 13)");

    initOpenGL();

    glutDisplayFunc(display);
    glutReshapeFunc(reshape);
    glutSpecialFunc(specialKeys);
    glutKeyboardFunc(keyboard);
    glutMouseFunc(mouseButton);
    glutMotionFunc(mouseMotion);

    glutMainLoop();
    return 0;
}