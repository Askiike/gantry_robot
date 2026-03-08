# 将sw2urfd输出的文件夹sw2urfdDir文件夹下运行URFD1ToROS2.py文件 , 构建包之后 ,执行display_robot.launch.py文件显示机器人模型


import os
import shutil
import subprocess

def create_named_folder():
    """创建与 sw2urdfDir 中第一个子文件夹同名的文件夹"""
    base_dir = os.getcwd()
    my_urdf1_path = os.path.join(base_dir, 'sw2urdfDir')

    if os.path.isdir(my_urdf1_path):
        subfolders = [f for f in os.listdir(my_urdf1_path) if os.path.isdir(os.path.join(my_urdf1_path, f))]
        if subfolders:
            folder_name = subfolders[0]
            new_folder_path = os.path.join(base_dir, folder_name)
            os.makedirs(new_folder_path, exist_ok=True)
            print(f"创建了文件夹: {new_folder_path}")
            return new_folder_path, folder_name
        else:
            print("sw2urdfDir 中没有文件夹。")
    else:
        print("sw2urdfDir 文件夹不存在。")
    return None, None






def ros2_create_named_folder():
    """创建与 sw2urdfDir 中第一个子文件夹同名的 ROS 2 包"""
    base_dir = os.getcwd()
    my_urdf1_path = os.path.join(base_dir, 'sw2urdfDir')

    if os.path.isdir(my_urdf1_path):
        subfolders = [f for f in os.listdir(my_urdf1_path) if os.path.isdir(os.path.join(my_urdf1_path, f))]
        if subfolders:
            folder_name = subfolders[0]
            package_name = f'{folder_name}'

            # 使用 ros2 pkg create 命令创建 ROS 2 包
            try:
                subprocess.run(['ros2', 'pkg', 'create', package_name, '--build-type', 'ament_python'], check=True)
                print(f"创建了 ROS 2 包: {package_name}")
                # 创建 CMakeLists.txt 文件
                new_folder_path = os.path.join(base_dir, package_name)

                cmake_file_path = os.path.join(new_folder_path, 'CMakeLists.txt')
                cmake_content = f"""cmake_minimum_required(VERSION 3.5)

project({package_name})

find_package(ament_cmake REQUIRED)

install(
DIRECTORY images launch meshes rviz urdf
DESTINATION share/${{PROJECT_NAME}}
)

if(BUILD_TESTING)
find_package(ament_lint_auto REQUIRED)
ament_lint_auto_find_test_dependencies()
endif()

ament_package()
"""
                with open(cmake_file_path, 'w', encoding='utf-8') as cmake_file:
                    cmake_file.write(cmake_content)
                print(f"生成了 CMakeLists.txt 文件: {cmake_file_path}")

                return package_name, folder_name  # 确保返回两个值
            except subprocess.CalledProcessError as e:
                print(f"创建包失败: {e}")
                return None, None  # 如果失败，返回 None
        else:
            print("sw2urdfDir 中没有文件夹。")
    else:
        print("sw2urdfDir 文件夹不存在。")
    
    return None, None  # 确保返回两个值

def copy_files_to_new_folder(new_folder_path):
    """拷贝 lesson_urdf 中的指定文件和文件夹到新创建的文件夹"""
    lesson_urdf_path = os.path.join(os.getcwd(), 'lesson_urdf')

    items_to_copy = ['launch', 'meshes', 'urdf', 'rviz', 'setup.py', 'package.xml']
    for item in items_to_copy:
        src_path = os.path.join(lesson_urdf_path, item)
        if os.path.exists(src_path):
            if os.path.isdir(src_path):
                shutil.copytree(src_path, os.path.join(new_folder_path, item))
            else:
                shutil.copy(src_path, new_folder_path)
            print(f"拷贝了: {src_path} 到 {new_folder_path}")
        else:
            print(f"源文件或文件夹不存在: {src_path}")

def modify_files(new_folder_path, folder_name):
    """修改 package.xml 和 setup.py 文件内容"""
    package_xml_path = os.path.join(new_folder_path, 'package.xml')
    setup_py_path = os.path.join(new_folder_path, 'setup.py')

    # 修改 package.xml
    if os.path.exists(package_xml_path):
        with open(package_xml_path, 'r') as file:
            content = file.read()
        content = content.replace("<name>lesson_urdf</name>", f"<name>{folder_name}</name>")
        content = content.replace('<maintainer email="olmer@gmail.com">ros-industrial</maintainer>',
                                  '<maintainer email="sixi@qq.com">ros-industrial</maintainer>')
        with open(package_xml_path, 'w') as file:
            file.write(content)
        print(f"修改了 package.xml: {package_xml_path}")

    # 修改 setup.py
    if os.path.exists(setup_py_path):
        with open(setup_py_path, 'r') as file:
            content = file.read()
        content = content.replace("package_name = 'lesson_urdf'", f"package_name = '{folder_name}'")
        with open(setup_py_path, 'w') as file:
            file.write(content)
        print(f"修改了 setup.py: {setup_py_path}")

def clear_and_copy_meshes(new_folder_path, folder_name):
    """清空 meshes/visual 和 meshes/collision，并拷贝 sw2urdfDir 中的文件"""
    meshes_path = os.path.join(new_folder_path, 'meshes')
    visual_path = os.path.join(meshes_path, 'visual')
    collision_path = os.path.join(meshes_path, 'collision')

    # 清空文件夹
    for path in [visual_path, collision_path]:
        if os.path.exists(path):
            shutil.rmtree(path)  # 删除文件夹及其内容
        os.makedirs(path)  # 重新创建空文件夹
        print(f"清空并重新创建文件夹: {path}")

    # 拷贝 sw2urdfDir 中的文件
    my_urdf1_path = os.path.join(os.getcwd(), 'sw2urdfDir', folder_name, 'meshes')
    for file in os.listdir(my_urdf1_path):
        src_file = os.path.join(my_urdf1_path, file)
        if os.path.isfile(src_file):
            shutil.copy(src_file, visual_path)
            shutil.copy(src_file, collision_path)
            print(f"拷贝了文件: {src_file} 到 {visual_path} 和 {collision_path}")

def clear_and_copy_urdf(new_folder_path, folder_name):
    """清空 urdf 文件夹并拷贝 .urdf 文件"""
    urdf_path = os.path.join(new_folder_path, 'urdf')
    # 清空文件夹
    if os.path.exists(urdf_path):
        shutil.rmtree(urdf_path)
    os.makedirs(urdf_path)
    print(f"清空并重新创建文件夹: {urdf_path}")

    # 拷贝 .urdf 文件
    my_urdf1_path = os.path.join(os.getcwd(), 'sw2urdfDir', folder_name, 'urdf')
    for file in os.listdir(my_urdf1_path):
        if file.endswith('.urdf'):
            src_file = os.path.join(my_urdf1_path, file)
            shutil.copy(src_file, urdf_path)
            print(f"拷贝了文件: {src_file} 到 {urdf_path}")








def modify_urdf_and_launch_files(new_folder_path, folder_name):
    """修改 urdf 和 launch 文件中的路径"""
    # 修改 .urdf 文件
    urdf_files_path = os.path.join(new_folder_path, 'urdf')
    for file in os.listdir(urdf_files_path):
        if file.endswith('.urdf'):
            urdf_file_path = os.path.join(urdf_files_path, file)
            
            # 读取文件内容
            with open(urdf_file_path, 'r') as f:
                lines = f.readlines()
            
            # 检查并删除 encoding 属性
            if lines and lines[0].strip().startswith('<?xml') and 'encoding' in lines[0]:
                lines[0] = '<?xml version="1.0"?>\n'  # 替换第一行
                print(f"删除了 encoding 属性: {urdf_file_path}")
            
            # 替换文件中的路径
            content = ''.join(lines).replace('/meshes/', '/meshes/visual/')
            
            # 写回修改后的内容
            with open(urdf_file_path, 'w') as f:
                f.write(content)
            print(f"修改了 URDF 文件: {urdf_file_path}")




    # 修改 display_robot launch 文件
    display_robot_launch_path = os.path.join(new_folder_path, 'launch', 'display_robot.launch.py')
    if os.path.exists(display_robot_launch_path):
        with open(display_robot_launch_path, 'r') as f:
            content = f.read()
        content = content.replace("bringup_dir = get_package_share_directory('lesson_urdf')",
                                  f"bringup_dir = get_package_share_directory('{folder_name}')")
        content = content.replace("default_value=os.path.join(bringup_dir, 'urdf', 'planar_3dof.urdf')",
                                  f"default_value=os.path.join(bringup_dir, 'urdf', '{folder_name}.urdf')")
        with open(display_robot_launch_path, 'w') as f:
            f.write(content)
        print(f"修改了 display_robot_launch 文件: {display_robot_launch_path}")


    # 修改 gazebo launch 文件
    gazebo_launch_path = os.path.join(new_folder_path, 'launch', 'gazebo.launch.py')
    if os.path.exists(gazebo_launch_path):
        with open(gazebo_launch_path, 'r') as f:
            content = f.read()
        content = content.replace("lesson_urdf",f"{folder_name}")
        with open(gazebo_launch_path, 'w') as f:
            f.write(content)
        print(f"修改了 gazebo_launch 文件: {gazebo_launch_path}")




if __name__ == "__main__":
    new_folder_path, folder_name = ros2_create_named_folder()

    if new_folder_path:
        copy_files_to_new_folder(new_folder_path)
        modify_files(new_folder_path, folder_name)
        clear_and_copy_meshes(new_folder_path, folder_name)
        clear_and_copy_urdf(new_folder_path, folder_name)
        modify_urdf_and_launch_files(new_folder_path, folder_name)
