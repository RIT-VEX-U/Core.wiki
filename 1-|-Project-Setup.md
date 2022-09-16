## Creating a Project

First you'll need to [install VEXcode Pro V5](https://www.vexrobotics.com/vexcode/install/v5#:~:text=Download%20VEXcode%20Pro%20V5%20%2D%20v2.0.5), and [the git terminal](https://git-scm.com/downloads). Make sure VEXcode is the "Pro" version, and not "Blocks and Text". Open it up and create a new project with File->New. 

Go to the [GitHub Organization](https://github.com/RIT-VEX-U) and create a new repository. Make sure to initialize it without the readme, license, or gitignore files. Then, follow GitHub's tutorial for [generating a SSH key.](https://docs.github.com/en/authentication/connecting-to-github-with-ssh/generating-a-new-ssh-key-and-adding-it-to-the-ssh-agent)

Next you'll need to create a Git project there. Go to the project you just created (Usually Documents/vexcode-projects), right click and select "Git bash here".

Create a local repository and push the repo to GitHub with the following commands:
```bash:
git init
git add .
git commit -m "Initial Commit"
git remote add origin git@github.com:RIT-VEX-U/[repo name].git
git push --set-upstream origin main
```

## Git Subrepo

The next part is to install the RIT Core Repository. In order to do this, you need to install tool called [Git Subrepo](https://github.com/ingydotnet/git-subrepo). Follow the installation instructions there (You can install it right into your git bash terminal). When that's done, go back to the project directory, and use this command to clone Core:
```bash:
git subrepo clone git@github.com:RIT-VEX-U/Core.git core
```
This will create a new folder in your project called "core", and contains all the libraries the RIT team uses.

## Build System

Before you're able to start coding, VEXcode needs to know about the new files. This is done by using the file [project_name].v5code which contains names of all the files in the project. You can download [this script](https://github.com/RIT-VEX-U/Core/releases/download/scripts/fix_v5code.sh) to add all the new files to the project file. Simply run it in the project directory with the git shell.
```bash:
./fix_v5code.sh
```

The project still needs build information. This is kept in a file called "makefile". Open it as a text document, and add the following lines at the end of the section "# location of the project source cpp and c files":
```
SRC_C += $(wildcard core/src/*.cpp)
SRC_C += $(wildcard core/src/*.c)
SRC_C += $(wildcard core/src/*/*.cpp)
SRC_C += $(wildcard core/src/*/*.c)
SRC_C += $(wildcard core/src/*/*/*.c)
SRC_C += $(wildcard core/src/*/*/*.cpp)
```

And this under the section "# location of include files that c and cpp files depend on":
```
SRC_H += $(wildcard core/include/*.h)
SRC_H += $(wildcard core/include/*/*.h)
```

Finally, it is suggested you add a file called "core.h" to your include/ folder. it should look [something like this](https://github.com/RIT-VEX-U/2021-2022-BIG/blob/cbb57fe450c8837ef1034bc787fc434c0feae5d1/include/core.h). Note that the includes are listed as "../core/include".