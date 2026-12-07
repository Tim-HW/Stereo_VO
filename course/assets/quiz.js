// twin_vo course: multiple-choice quiz widget.
//
// Markup (one block per question; data-answer is the 0-based index of the right option):
//
//   <div class="quiz" data-answer="1">
//     <p class="q">Question?</p>
//     <div class="options">
//       <button>Option A</button>
//       <button>Option B</button>
//     </div>
//     <p class="feedback">Why B is right, and what A gets wrong.</p>
//   </div>
//
// One attempt per question: the first click locks it, marks it, and shows the explanation.
// An element with class "quiz-score" and data-for="<container id>" shows the running score.

(function () {
  function updateScores() {
    document.querySelectorAll(".quiz-score").forEach(function (el) {
      const root = document.getElementById(el.dataset.for) || document;
      const all = root.querySelectorAll(".quiz");
      const done = root.querySelectorAll(".quiz.answered");
      const right = root.querySelectorAll(".quiz.answered.right");
      el.textContent = done.length === 0 ? all.length + " questions"
        : right.length + " / " + done.length + " right" + (done.length < all.length ? " so far" : "");
    });
  }

  function setup(quiz) {
    const answer = parseInt(quiz.dataset.answer, 10);
    const buttons = quiz.querySelectorAll(".options button");
    const feedback = quiz.querySelector(".feedback");
    buttons.forEach(function (button, i) {
      button.type = "button";
      button.addEventListener("click", function () {
        if (quiz.classList.contains("answered")) return;
        quiz.classList.add("answered");
        const right = i === answer;
        if (right) quiz.classList.add("right");
        buttons.forEach(function (b, j) {
          b.disabled = true;
          if (j === answer) b.classList.add("correct");
          else if (j === i) b.classList.add("wrong");
        });
        if (feedback) {
          feedback.insertAdjacentHTML("afterbegin",
            right ? '<b class="ok">Right.</b> ' : '<b class="no">Not quite.</b> ');
          feedback.classList.add("show");
        }
        updateScores();
      });
    });
  }

  document.addEventListener("DOMContentLoaded", function () {
    document.querySelectorAll(".quiz").forEach(setup);
    updateScores();
  });
})();
