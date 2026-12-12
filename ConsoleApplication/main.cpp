#include <algorithm>
#include <cctype>
#include <clocale>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <locale>
#include <string>
#include <vector>

#include <GL/freeglut.h>

#include "json.hpp"

const double kPi = 3.14159265358979323846;

// Векторы
struct Vec3 {
    double x = 0.0, y = 0.0, z = 0.0;
};

Vec3 operator+(const Vec3& a, const Vec3& b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
Vec3 operator-(const Vec3& a, const Vec3& b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
Vec3 operator*(const Vec3& a, double k) { return {a.x * k, a.y * k, a.z * k}; }
double Dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

Vec3 Cross(const Vec3& a, const Vec3& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

// Единичный вектор; для нулевого вектора возвращает ось Z.
Vec3 Normalize(const Vec3& a) {
    double len = std::sqrt(Dot(a, a));
    return len > 1e-12 ? a * (1.0 / len) : Vec3{0.0, 0.0, 1.0};
}

// Поворот вокруг оси Y на angleY, затем вокруг оси X на angleX (градусы).
Vec3 Rotate(const Vec3& v, double angleX, double angleY) {
    double ax = angleX * kPi / 180.0, ay = angleY * kPi / 180.0;
    double x = std::cos(ay) * v.x + std::sin(ay) * v.z;
    double z = -std::sin(ay) * v.x + std::cos(ay) * v.z;
    double y = std::cos(ax) * v.y - std::sin(ax) * z;
    z = std::sin(ax) * v.y + std::cos(ax) * z;
    return {x, y, z};
}

// Конфигурация
enum class Model { Lambert, Phong, TorranceSparrow };

// Параметры из config.json; lightDirection задает направление НА источник света.
struct Config {
    std::string inputFile, outputFile, outputFormat;
    double depthThreshold, depthScale;
    Model model;
    Vec3 baseColor;
    double ka, kd, ks, shininess, roughness, f0;
    Vec3 lightDirection;
    double lightIntensity;
    double angleX, angleY;
    int width, height;
};

Config cfg;

// Читает и проверяет config.json; при ошибке выводит причину и возвращает false.
bool LoadConfig(const std::string& path) {
    mj::Value root;
    std::string error;
    if (!mj::parseFile(path, root, error)) {
        std::cerr << "[Error] config: " << error << std::endl;
        return false;
    }

    cfg.inputFile = root["input"]["file_name"].str("DepthMap_13.dat");
    cfg.depthThreshold = root["input"]["depth_threshold"].num(1e-4);
    cfg.depthScale = root["input"]["depth_scale"].num(1.0);
    cfg.outputFile = root["output"]["file_name"].str("result.obj");
    cfg.outputFormat = root["output"]["format"].str("obj");

    const mj::Value& rm = root["reflection_model"];
    std::string type = rm["type"].str("phong");
    if (type == "lambert") cfg.model = Model::Lambert;
    else if (type == "phong") cfg.model = Model::Phong;
    else if (type == "torrance_sparrow") cfg.model = Model::TorranceSparrow;
    else {
        std::cerr << "[Error] unknown reflection_model.type: " << type
                  << " (lambert | phong | torrance_sparrow)" << std::endl;
        return false;
    }
    cfg.baseColor = {rm["base_color"].at(0, 0.35), rm["base_color"].at(1, 0.65), rm["base_color"].at(2, 0.95)};
    cfg.ka = rm["ka"].num(0.10);
    cfg.kd = rm["kd"].num(0.70);
    cfg.ks = rm["ks"].num(0.50);
    cfg.shininess = rm["shininess"].num(40.0);
    cfg.roughness = rm["roughness"].num(0.25);
    cfg.f0 = rm["f0"].num(0.60);
    if (cfg.roughness <= 0.0) {
        std::cerr << "[Error] roughness must be positive" << std::endl;
        return false;
    }

    const mj::Value& light = root["light"];
    cfg.lightDirection = {light["direction"].at(0, 0.4), light["direction"].at(1, 0.5), light["direction"].at(2, 1.0)};
    cfg.lightIntensity = light["intensity"].num(1.0);

    const mj::Value& camera = root["camera"];
    cfg.angleX = camera["rotation_deg"].at(0, 20.0);
    cfg.angleY = camera["rotation_deg"].at(1, -30.0);
    cfg.width = static_cast<int>(camera["window_width"].num(900));
    cfg.height = static_cast<int>(camera["window_height"].num(700));
    if (cfg.width < 16 || cfg.height < 16) {
        std::cerr << "[Error] window_width and window_height must be at least 16" << std::endl;
        return false;
    }
    return true;
}

// 1. Чтение карты глубины
// Читает файл: Height и Width (double), затем Height*Width значений double.
bool ReadDepthMap(const std::string& filename, std::vector<double>& depthData, int& width, int& height) {
    std::ifstream file(filename, std::ios::binary | std::ios::ate);
    if (!file.is_open()) {
        std::cerr << "[Error] Cannot open file: " << filename << std::endl;
        return false;
    }
    std::streamoff fileSize = file.tellg();
    file.seekg(0);

    double dHeight = 0.0, dWidth = 0.0;
    file.read(reinterpret_cast<char*>(&dHeight), sizeof(double));
    file.read(reinterpret_cast<char*>(&dWidth), sizeof(double));
    if (!file || dHeight <= 1.0 || dWidth <= 1.0 || dHeight > 20000.0 || dWidth > 20000.0) {
        std::cerr << "[Error] Invalid dimensions in file header" << std::endl;
        return false;
    }
    height = static_cast<int>(dHeight);
    width = static_cast<int>(dWidth);

    size_t total = static_cast<size_t>(height) * width;
    if (fileSize < static_cast<std::streamoff>((2 + total) * sizeof(double))) {
        std::cerr << "[Error] File is shorter than its header says (" << width << " x " << height << ")" << std::endl;
        return false;
    }
    depthData.resize(total);
    file.read(reinterpret_cast<char*>(depthData.data()), static_cast<std::streamsize>(total * sizeof(double)));
    std::cout << "Loaded depth map: " << width << " x " << height << std::endl;
    return true;
}

// 2. Триангуляция
struct Triangle {
    int v1, v2, v3;
    Vec3 normal;
};

std::vector<Vec3> vertices;
std::vector<Vec3> vertexNormals;
std::vector<Triangle> triangles;
double modelRadius = 1.0;

// Добавляет треугольник и вычисляет нормаль его грани.
void AddTriangle(int a, int b, int c) {
    Vec3 normal = Normalize(Cross(vertices[b] - vertices[a], vertices[c] - vertices[a]));
    triangles.push_back({a, b, c, normal});
}

// Триангулирует квад из четырех соседних точек (-1 - точки нет): четыре точки дают два
// треугольника, три - один, меньше трех - ни одного.
void TriangulateQuad(int tl, int tr, int bl, int br) {
    int valid = (tl >= 0) + (tr >= 0) + (bl >= 0) + (br >= 0);
    if (valid < 3) return;
    if (valid == 4) {
        AddTriangle(tl, bl, tr);
        AddTriangle(tr, bl, br);
    } else if (br < 0) AddTriangle(tl, bl, tr);
    else if (tl < 0) AddTriangle(tr, bl, br);
    else if (tr < 0) AddTriangle(tl, bl, br);
    else AddTriangle(tl, br, tr);
}

// Строит вершины, треугольники и нормали; точки с глубиной не выше порога считаются фоном.
bool BuildMesh(const std::vector<double>& depthData, int width, int height) {
    double sumZ = 0.0;
    size_t validCount = 0;
    for (double z : depthData)
        if (z > cfg.depthThreshold) {
            sumZ += z;
            ++validCount;
        }
    if (validCount == 0) {
        std::cerr << "[Error] No non-zero points found." << std::endl;
        return false;
    }
    double meanZ = sumZ / validCount;

    std::vector<int> vertexIndex(depthData.size(), -1);
    for (int y = 0; y < height; ++y)
        for (int x = 0; x < width; ++x) {
            size_t pos = static_cast<size_t>(y) * width + x;
            if (depthData[pos] <= cfg.depthThreshold) continue;
            vertexIndex[pos] = static_cast<int>(vertices.size());
            vertices.push_back({x - width / 2.0, height / 2.0 - y, (depthData[pos] - meanZ) * cfg.depthScale});
        }

    for (int y = 0; y + 1 < height; ++y)
        for (int x = 0; x + 1 < width; ++x) {
            size_t pos = static_cast<size_t>(y) * width + x;
            TriangulateQuad(vertexIndex[pos], vertexIndex[pos + 1], vertexIndex[pos + width],
                            vertexIndex[pos + width + 1]);
        }

    // Нормаль вершины - сумма нормалей смежных граней, взвешенных по площади
    vertexNormals.assign(vertices.size(), Vec3());
    for (const Triangle& t : triangles) {
        Vec3 areaNormal = Cross(vertices[t.v2] - vertices[t.v1], vertices[t.v3] - vertices[t.v1]);
        for (int i : {t.v1, t.v2, t.v3}) vertexNormals[i] = vertexNormals[i] + areaNormal;
    }
    for (Vec3& n : vertexNormals) n = Normalize(n);

    for (const Vec3& v : vertices) modelRadius = std::max(modelRadius, std::sqrt(Dot(v, v)));
    std::cout << "Vertices: " << vertices.size() << ", Triangles: " << triangles.size() << std::endl;
    return true;
}

// 3. Экспорт оболочки
// Формат PLY.
void WritePly(std::ostream& out) {
    out << "ply\nformat ascii 1.0\ncomment Exported by DepthMap Converter (Variant 13)\n"
        << "element vertex " << vertices.size() << "\nproperty float x\nproperty float y\nproperty float z\n"
        << "element face " << triangles.size() << "\nproperty list uchar int vertex_indices\nend_header\n";
    for (const Vec3& v : vertices) out << v.x << ' ' << v.y << ' ' << v.z << '\n';
    for (const Triangle& t : triangles) out << "3 " << t.v1 << ' ' << t.v2 << ' ' << t.v3 << '\n';
}

// Формат OBJ (индексы вершин начинаются с 1).
void WriteObj(std::ostream& out) {
    out << "# Exported by DepthMap Converter (Variant 13)\no DepthMapSurface\n";
    for (const Vec3& v : vertices) out << "v " << v.x << ' ' << v.y << ' ' << v.z << '\n';
    for (const Vec3& n : vertexNormals) out << "vn " << n.x << ' ' << n.y << ' ' << n.z << '\n';
    for (const Triangle& t : triangles)
        out << "f " << t.v1 + 1 << "//" << t.v1 + 1 << ' ' << t.v2 + 1 << "//" << t.v2 + 1 << ' '
            << t.v3 + 1 << "//" << t.v3 + 1 << '\n';
}

// Формат STL (вершины не индексируются).
void WriteStl(std::ostream& out) {
    out << "solid DepthMapSurface\n";
    for (const Triangle& t : triangles) {
        out << "  facet normal " << t.normal.x << ' ' << t.normal.y << ' ' << t.normal.z << "\n    outer loop\n";
        for (int i : {t.v1, t.v2, t.v3})
            out << "      vertex " << vertices[i].x << ' ' << vertices[i].y << ' ' << vertices[i].z << '\n';
        out << "    endloop\n  endfacet\n";
    }
    out << "endsolid DepthMapSurface\n";
}

// Записывает оболочку в файл формата ply, obj или stl (ASCII).
bool ExportMesh(const std::string& filename, std::string format) {
    std::transform(format.begin(), format.end(), format.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    void (*write)(std::ostream&) = nullptr;
    if (format == "ply") write = WritePly;
    else if (format == "obj") write = WriteObj;
    else if (format == "stl") write = WriteStl;
    else {
        std::cerr << "[Error] Unknown output.format: " << format << " (ply | obj | stl)" << std::endl;
        return false;
    }

    std::ofstream out(filename);
    if (!out.is_open()) {
        std::cerr << "[Error] Cannot create file: " << filename << std::endl;
        return false;
    }
    out.imbue(std::locale::classic());  // десятичная точка независимо от региональных настроек
    out << std::fixed << std::setprecision(4);
    write(out);
    std::cout << "Exported (" << format << ") to: " << filename << std::endl;
    return true;
}

// 4. Модели отражения света
// Зеркальная составляющая модели Фонга.
double PhongSpecular(const Vec3& N, const Vec3& L, const Vec3& V) {
    Vec3 R = N * (2.0 * Dot(N, L)) - L;
    return cfg.ks * std::pow(std::max(0.0, Dot(R, V)), cfg.shininess);
}

// Зеркальная составляющая модели Торренса-Сперроу: D - распределение Бекмана,
// G - затенение и маскирование, F - коэффициент Френеля (приближение Шлика).
double TorranceSparrowSpecular(const Vec3& N, const Vec3& L, const Vec3& V) {
    const double eps = 1e-4;
    double nl = Dot(N, L);
    Vec3 H = Normalize(L + V);
    double nh = std::max(Dot(N, H), eps);
    double nv = std::max(Dot(N, V), eps);
    double vh = std::max(Dot(V, H), eps);

    double m2 = cfg.roughness * cfg.roughness;
    double D = std::exp(-(1.0 - nh * nh) / (nh * nh * m2)) / (kPi * m2 * nh * nh * nh * nh);
    double G = std::min({1.0, 2.0 * nh * nv / vh, 2.0 * nh * nl / vh});
    double F = cfg.f0 + (1.0 - cfg.f0) * std::pow(1.0 - vh, 5.0);
    return cfg.ks * D * G * F / (4.0 * std::max(nl, eps) * nv) * nl;
}

// Цвет точки по выбранной модели; N - нормаль, L - на источник света, V - на наблюдателя.
// Результат: цвет * (ka + kd * max(0, N.L)) + блик; поверхность двусторонняя.
Vec3 Shade(Vec3 N, const Vec3& L, const Vec3& V) {
    if (Dot(N, V) < 0.0) N = N * -1.0;
    double nl = Dot(N, L);

    double specular = 0.0;
    if (nl > 0.0 && cfg.model == Model::Phong) specular = PhongSpecular(N, L, V);
    if (nl > 0.0 && cfg.model == Model::TorranceSparrow) specular = TorranceSparrowSpecular(N, L, V);

    double diffuse = (cfg.ka + cfg.kd * std::max(0.0, nl)) * cfg.lightIntensity;
    double highlight = specular * cfg.lightIntensity;
    return {cfg.baseColor.x * diffuse + highlight, cfg.baseColor.y * diffuse + highlight,
            cfg.baseColor.z * diffuse + highlight};
}

// 5. Canvas: буфер кадра и растеризатор
int canvasWidth = 0, canvasHeight = 0;
std::vector<unsigned char> canvas;  // RGB; первая строка буфера - нижняя строка изображения
std::vector<double> depthBuffer;

double angleX = 0.0, angleY = 0.0, zoom = 1.0;

// Вершина после поворота и проекции на экран.
struct ScreenVertex {
    double x, y, z;
    Vec3 normal;
};

// Записывает цвет (компоненты 0..1) в пиксель (x, y); y отсчитывается от верхней строки.
void SetPixel(int x, int y, const Vec3& c) {
    unsigned char* p = &canvas[(static_cast<size_t>(canvasHeight - 1 - y) * canvasWidth + x) * 3];
    p[0] = static_cast<unsigned char>(std::min(1.0, std::max(0.0, c.x)) * 255.0 + 0.5);
    p[1] = static_cast<unsigned char>(std::min(1.0, std::max(0.0, c.y)) * 255.0 + 0.5);
    p[2] = static_cast<unsigned char>(std::min(1.0, std::max(0.0, c.z)) * 255.0 + 0.5);
}

// Закрашивает треугольник: для каждого пикселя барицентрические координаты, z-буфер,
// интерполяция нормали и расчет цвета по модели отражения.
void DrawTriangle(const ScreenVertex& a, const ScreenVertex& b, const ScreenVertex& c, const Vec3& toLight) {
    double area = (b.x - a.x) * (c.y - a.y) - (c.x - a.x) * (b.y - a.y);
    if (std::fabs(area) < 1e-12) return;

    double minX = std::min({a.x, b.x, c.x}), maxX = std::max({a.x, b.x, c.x});
    double minY = std::min({a.y, b.y, c.y}), maxY = std::max({a.y, b.y, c.y});
    if (maxX < 0 || maxY < 0 || minX > canvasWidth - 1 || minY > canvasHeight - 1) return;
    int x0 = static_cast<int>(std::max(0.0, std::floor(minX)));
    int x1 = static_cast<int>(std::min<double>(canvasWidth - 1, std::ceil(maxX)));
    int y0 = static_cast<int>(std::max(0.0, std::floor(minY)));
    int y1 = static_cast<int>(std::min<double>(canvasHeight - 1, std::ceil(maxY)));

    const Vec3 toViewer = {0.0, 0.0, 1.0};  // ортографическая проекция
    for (int y = y0; y <= y1; ++y)
        for (int x = x0; x <= x1; ++x) {
            double px = x + 0.5, py = y + 0.5;
            double l0 = ((b.x - px) * (c.y - py) - (c.x - px) * (b.y - py)) / area;
            double l1 = ((c.x - px) * (a.y - py) - (a.x - px) * (c.y - py)) / area;
            double l2 = 1.0 - l0 - l1;
            if (l0 < -1e-9 || l1 < -1e-9 || l2 < -1e-9) continue;

            double z = l0 * a.z + l1 * b.z + l2 * c.z;  // чем больше z, тем ближе к наблюдателю
            size_t index = static_cast<size_t>(y) * canvasWidth + x;
            if (z <= depthBuffer[index]) continue;
            depthBuffer[index] = z;

            Vec3 normal = Normalize(a.normal * l0 + b.normal * l1 + c.normal * l2);
            SetPixel(x, y, Shade(normal, toLight, toViewer));
        }
}

// Строит изображение оболочки в буфере canvas.
void RenderCanvas() {
    canvas.assign(static_cast<size_t>(canvasWidth) * canvasHeight * 3, 0);
    for (int y = 0; y < canvasHeight; ++y)
        for (int x = 0; x < canvasWidth; ++x) SetPixel(x, y, {0.14, 0.15, 0.18});
    depthBuffer.assign(static_cast<size_t>(canvasWidth) * canvasHeight, -std::numeric_limits<double>::infinity());

    double scale = 0.45 * std::min(canvasWidth, canvasHeight) / modelRadius * zoom;
    std::vector<ScreenVertex> screen(vertices.size());
    for (size_t i = 0; i < vertices.size(); ++i) {
        Vec3 p = Rotate(vertices[i], angleX, angleY);
        screen[i] = {canvasWidth / 2.0 + scale * p.x, canvasHeight / 2.0 - scale * p.y, p.z,
                     Rotate(vertexNormals[i], angleX, angleY)};
    }

    Vec3 toLight = Normalize(cfg.lightDirection);
    for (const Triangle& t : triangles) DrawTriangle(screen[t.v1], screen[t.v2], screen[t.v3], toLight);
}

// 6. Окно FreeGLUT
bool isDragging = false;
int lastMouseX = 0, lastMouseY = 0;

// Показывает название модели в заголовке окна.
void UpdateTitle() {
    const char* names[] = {"Lambert", "Phong", "Torrance-Sparrow"};
    std::string title = std::string("Lab 4: Canvas - ") + names[static_cast<int>(cfg.model)];
    glutSetWindowTitle(title.c_str());
}

// Перестраивает изображение и запрашивает перерисовку окна.
void Redraw() {
    RenderCanvas();
    glutPostRedisplay();
}

// Выводит canvas в окно командой glDrawPixels.
void display() {
    glClear(GL_COLOR_BUFFER_BIT);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glRasterPos2f(-1.0f, -1.0f);
    glDrawPixels(canvasWidth, canvasHeight, GL_RGB, GL_UNSIGNED_BYTE, canvas.data());
    glutSwapBuffers();
}

// Размер canvas следует за размером окна.
void reshape(int w, int h) {
    canvasWidth = std::max(w, 16);
    canvasHeight = std::max(h, 16);
    glViewport(0, 0, w, h);
    RenderCanvas();
}

// Стрелки: вращение модели.
void specialKeys(int key, int, int) {
    switch (key) {
        case GLUT_KEY_UP: angleX -= 5.0; break;
        case GLUT_KEY_DOWN: angleX += 5.0; break;
        case GLUT_KEY_LEFT: angleY -= 5.0; break;
        case GLUT_KEY_RIGHT: angleY += 5.0; break;
        default: return;
    }
    Redraw();
}

// Клавиши: 1-3 - модель отражения, +/- - масштаб, R - сброс вида, Esc - выход.
void keyboard(unsigned char key, int, int) {
    switch (key) {
        case '1': cfg.model = Model::Lambert; UpdateTitle(); break;
        case '2': cfg.model = Model::Phong; UpdateTitle(); break;
        case '3': cfg.model = Model::TorranceSparrow; UpdateTitle(); break;
        case '+': case '=': zoom *= 1.1; break;
        case '-': case '_': zoom /= 1.1; break;
        case 'r': case 'R': angleX = cfg.angleX; angleY = cfg.angleY; zoom = 1.0; break;
        case 27: std::exit(0);
        default: return;
    }
    Redraw();
}

// Левая кнопка начинает вращение, колесо мыши меняет масштаб.
void mouseButton(int button, int state, int x, int y) {
    if (button == GLUT_LEFT_BUTTON) {
        isDragging = (state == GLUT_DOWN);
        lastMouseX = x;
        lastMouseY = y;
    } else if (state == GLUT_DOWN && (button == 3 || button == 4)) {  // freeglut: колесо = кнопки 3 и 4
        zoom *= (button == 3) ? 1.1 : 1.0 / 1.1;
        Redraw();
    }
}

// Вращение модели при движении мыши с нажатой левой кнопкой.
void mouseMotion(int x, int y) {
    if (!isDragging) return;
    angleY += (x - lastMouseX) * 0.5;
    angleX += (y - lastMouseY) * 0.5;
    lastMouseX = x;
    lastMouseY = y;
    Redraw();
}

// Конвейер: конфигурация, карта глубины, оболочка, экспорт, окно. Аргумент: путь к config.json.
int main(int argc, char** argv) {
    std::string configPath = argc > 1 ? argv[1] : "config.json";
    std::vector<double> depthData;
    int width = 0, height = 0;
    if (!LoadConfig(configPath) || !ReadDepthMap(cfg.inputFile, depthData, width, height) ||
        !BuildMesh(depthData, width, height) || !ExportMesh(cfg.outputFile, cfg.outputFormat)) {
        std::cout << "Press Enter to exit..." << std::endl;
        std::cin.get();
        return 1;
    }

    angleX = cfg.angleX;
    angleY = cfg.angleY;
    canvasWidth = cfg.width;
    canvasHeight = cfg.height;

    glutInit(&argc, argv);
    glutInitDisplayMode(GLUT_DOUBLE | GLUT_RGB);
    glutInitWindowSize(cfg.width, cfg.height);
    glutCreateWindow("Lab 4");
    UpdateTitle();
    glutDisplayFunc(display);
    glutReshapeFunc(reshape);
    glutSpecialFunc(specialKeys);
    glutKeyboardFunc(keyboard);
    glutMouseFunc(mouseButton);
    glutMotionFunc(mouseMotion);
    RenderCanvas();
    glutMainLoop();
    return 0;
}
